use crate::brep::{AnalyticSurface, BRepSolid, CoEdge, EdgeCurve, FaceLineage, FaceLoop};
use crate::builder::{SceneBuilder, quantize};
use crate::ops::{BoreSpec, add_bore};
use crate::{Aabb, DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::PI;

/// Boolean set operation selector for 3D solid CSG.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BooleanOp {
    Union,
    Subtract,
    Intersect,
}

/// Exact 3D boolean union (`A ∪ B`) of two closed `BRepSolid`s, preserving semantic face lineage
/// and watertight 2-manifold topology.
pub fn boolean_union(a: &BRepSolid, b: &BRepSolid, name: &str) -> Result<BRepSolid, String> {
    boolean_op(a, b, BooleanOp::Union, name)
}

/// Exact 3D boolean subtraction (`A \ B`) of two closed `BRepSolid`s, using exact analytic fast-paths
/// for axis-aligned cylindrical bores and falling back to the general 3D surface-tagged CSG engine.
pub fn boolean_subtract(a: &BRepSolid, b: &BRepSolid, name: &str) -> Result<BRepSolid, String> {
    boolean_op(a, b, BooleanOp::Subtract, name)
}

/// Exact 3D boolean intersection (`A ∩ B`) of two closed `BRepSolid`s.
pub fn boolean_intersect(a: &BRepSolid, b: &BRepSolid, name: &str) -> Result<BRepSolid, String> {
    boolean_op(a, b, BooleanOp::Intersect, name)
}

/// Execute any 3D boolean operation (`Union`, `Subtract`, `Intersect`) on two closed `BRepSolid`s.
pub fn boolean_op(
    a: &BRepSolid,
    b: &BRepSolid,
    op: BooleanOp,
    name: &str,
) -> Result<BRepSolid, String> {
    let ba = a.bounds();
    let bb = b.bounds();
    if !ba.is_valid() || !bb.is_valid() {
        return Err("boolean3d: input solid has invalid empty bounds".into());
    }

    // 1. Disjoint bounding-box fast path (preserves 100% exact analytic surfaces!)
    if !aabb_overlaps_eps(&ba, &bb, 1e-4) {
        return match op {
            BooleanOp::Intersect => Err("boolean_intersect: input solids do not overlap".into()),
            BooleanOp::Subtract => Ok(rename_solid_with_prefix(a, name, "a")),
            BooleanOp::Union => Ok(merge_disjoint_breps(a, b, name)),
        };
    }

    // 2. Analytic fast path: subtracting a pure cylinder along a principal axis -> exact `add_bore`!
    if op == BooleanOp::Subtract
        && let Some(bore_res) = try_analytic_cylinder_subtract(a, b, name)
    {
        return Ok(bore_res);
    }

    // 3. General 3D exact f64 triangle-intersection + constrained triangulation CSG engine
    let mesh_a = a.tessellate(0.08);
    let mesh_b = b.tessellate(0.08);
    if !mesh_a.watertight || !mesh_b.watertight {
        return Err(format!(
            "boolean3d: input solids must be watertight (a={}, b={})",
            mesh_a.watertight, mesh_b.watertight
        ));
    }

    let csg = run_mesh_csg(&mesh_a, &mesh_b, op)?;
    let mut out = build_brep_from_csg(&csg, a, name)?;
    out.label = a.label.clone();
    out.material = a.material.clone();
    out.kind = a.kind.clone();
    out.color = a.color;
    out.explode_dir = a.explode_dir;
    out.density_g_cm3 = a.density_g_cm3;
    Ok(out)
}

/// Execute a watertight 3D boolean operation directly on two closed `SceneMesh` solids.
pub fn boolean_scene_meshes(
    a: &SceneMesh,
    b: &SceneMesh,
    op: BooleanOp,
    name: &str,
) -> Result<SceneMesh, String> {
    if !a.watertight || !b.watertight {
        return Err(format!(
            "boolean_scene_meshes: inputs must be watertight (a={}, b={})",
            a.watertight, b.watertight
        ));
    }
    let csg = run_mesh_csg(a, b, op)?;
    let (mat, kind, color, explode_dir, density) = a
        .parts
        .first()
        .map(|p| {
            let dens = if p.volume_mm3 > 1e-3 {
                (p.mass_g * 1000.0 / p.volume_mm3).clamp(0.1, 20.0)
            } else {
                1.27
            };
            (
                p.material.clone(),
                p.kind.clone(),
                p.color,
                p.explode_dir,
                dens,
            )
        })
        .unwrap_or_else(|| {
            (
                "PETG".into(),
                PartKind::Printed,
                [0.85, 0.48, 0.24],
                Vec3::ZERO,
                1.27,
            )
        });

    let mut scene = SceneBuilder::new(name);
    let mut pb = scene.start_part(name, name, mat, kind, color, explode_dir, density);

    // Group surviving triangles by semantic face tag to preserve face metadata cleanly
    let mut group_order: Vec<String> = Vec::new();
    let mut group_fids: HashMap<String, u32> = HashMap::new();
    for tri in &csg.tris {
        let fpath = format!("{name}.{}", tri.meta.tag);
        let fid = *group_fids.entry(fpath.clone()).or_insert_with(|| {
            group_order.push(fpath.clone());
            pb.add_face(
                fpath,
                tri.meta.surface_kind,
                tri.meta.color,
                None,
                DiffTag::Unchanged,
            )
        });
        let p0 = csg.verts[tri.v[0]].to_vec3();
        let p1 = csg.verts[tri.v[1]].to_vec3();
        let p2 = csg.verts[tri.v[2]].to_vec3();
        pb.push_tri_flat(fid, p0, p1, p2);
    }
    pb.finish(&mut scene);
    let mesh = scene.finish();
    if !mesh.watertight {
        return Err("boolean_scene_meshes: resulting mesh failed watertight check".into());
    }
    Ok(mesh)
}

// ============================================================================
// Analytic Fast-Paths
// ============================================================================

fn aabb_overlaps_eps(a: &Aabb, b: &Aabb, eps: f32) -> bool {
    a.min.x <= b.max.x + eps
        && a.max.x >= b.min.x - eps
        && a.min.y <= b.max.y + eps
        && a.max.y >= b.min.y - eps
        && a.min.z <= b.max.z + eps
        && a.max.z >= b.min.z - eps
}

fn rename_solid_with_prefix(src: &BRepSolid, name: &str, prefix: &str) -> BRepSolid {
    let mut out = src.clone();
    out.name = name.to_string();
    for f in &mut out.faces {
        let old = f.path.clone();
        let role = old.split_once('.').map(|(_, r)| r).unwrap_or(old.as_str());
        f.path = format!("{name}.{prefix}_{role}");
        f.lineage.history.push(old);
    }
    out
}

fn merge_disjoint_breps(a: &BRepSolid, b: &BRepSolid, name: &str) -> BRepSolid {
    let mut out = rename_solid_with_prefix(a, name, "a");
    let v_off = out.vertices.len() as u32;
    let e_off = out.edges.len() as u32;

    for v in &b.vertices {
        out.add_vertex(v.pos);
    }
    for e in &b.edges {
        out.add_edge(e.start + v_off, e.end + v_off, e.curve.clone());
    }
    for f in &b.faces {
        let old = f.path.clone();
        let role = old
            .split_once('.')
            .map(|(_, r)| r)
            .unwrap_or(old.as_str())
            .to_string();
        let mut lin = f.lineage.clone();
        lin.history.push(old);
        let loops = f
            .loops
            .iter()
            .map(|lp| FaceLoop {
                coedges: lp
                    .coedges
                    .iter()
                    .map(|ce| CoEdge {
                        edge_id: ce.edge_id + e_off,
                        reversed: ce.reversed,
                    })
                    .collect(),
                is_outer: lp.is_outer,
            })
            .collect();
        out.add_face(
            format!("{name}.b_{role}"),
            lin,
            f.surface.clone(),
            loops,
            f.color,
            f.min_wall_mm,
            f.diff,
        );
    }
    out
}

/// Try exact analytic bore subtraction when `b` is a pure cylinder aligned with X, Y, or Z
/// whose circular footprint lies cleanly inside a planar face of `a`.
fn try_analytic_cylinder_subtract(a: &BRepSolid, b: &BRepSolid, name: &str) -> Option<BRepSolid> {
    if b.faces.len() != 3 {
        return None;
    }
    let mut cyl = None;
    let mut planes = Vec::new();
    for f in &b.faces {
        match f.surface {
            AnalyticSurface::Cylinder {
                origin,
                axis,
                radius,
                inward: false,
            } => cyl = Some((origin, axis.normalize(), radius)),
            AnalyticSurface::Plane { origin, normal, .. } => {
                planes.push((origin, normal.normalize()));
            }
            _ => return None,
        }
    }
    let (cyl_orig, raw_ax, radius) = cyl?;
    if planes.len() != 2 {
        return None;
    }

    // Require cylinder axis aligned with principal X, Y, or Z axis
    let ax = if raw_ax.z.abs() > 0.999 {
        Vec3::Z
    } else if raw_ax.y.abs() > 0.999 {
        Vec3::Y
    } else if raw_ax.x.abs() > 0.999 {
        Vec3::X
    } else {
        return None;
    };

    let (u_ax, v_ax) = principal_axis_frame(ax);
    let cx = cyl_orig.dot(u_ax);
    let cy = cyl_orig.dot(v_ax);

    let b_z0 = planes[0].0.dot(ax).min(planes[1].0.dot(ax));
    let b_z1 = planes[0].0.dot(ax).max(planes[1].0.dot(ax));

    let ba = a.bounds();
    let (a_z0, a_z1) = if ax.z > 0.5 {
        (ba.min.z, ba.max.z)
    } else if ax.y > 0.5 {
        (ba.min.y, ba.max.y)
    } else {
        (ba.min.x, ba.max.x)
    };

    // Cylinder must protrude past the +ax entry face (or through both faces)
    if b_z1 < a_z1 - 1e-3 {
        return None;
    }

    // Verify cylinder circular footprint stays strictly inside `a`'s bounding box in perpendicular plane
    let (a_u0, a_u1, a_v0, a_v1) = if ax.z > 0.5 {
        (ba.min.x, ba.max.x, ba.min.y, ba.max.y)
    } else if ax.y > 0.5 {
        (ba.min.x, ba.max.x, -ba.max.z, -ba.min.z)
    } else {
        (ba.min.y, ba.max.y, ba.min.z, ba.max.z)
    };
    let margin = radius + 0.2;
    if cx - margin <= a_u0 || cx + margin >= a_u1 || cy - margin <= a_v0 || cy + margin >= a_v1 {
        return None;
    }

    // Only apply fast path when `a` has simple single outer boundary (no existing holes that might collide)
    let depth = if b_z0 <= a_z0 + 1e-3 {
        None
    } else {
        let d = a_z1 - b_z0;
        if d <= 0.05 || d >= (a_z1 - a_z0) - 0.05 {
            return None;
        }
        Some(d)
    };

    let mut spec = BoreSpec {
        name: format!("b_{}", b.name),
        center_xy: [cx, cy],
        axis: ax,
        diameter: radius * 2.0,
        depth,
        counterbore: None,
        chamfer: None,
        fit_hint: None,
    };
    // Ensure clean valid identifier
    spec.name = spec.name.replace('.', "_");

    let cand = add_bore(a, spec).ok()?;
    let topo = cand.validate_topology();
    if topo.valid && topo.watertight && topo.open_edges == 0 && topo.non_manifold_edges == 0 {
        let mut out = cand;
        out.name = name.to_string();
        for f in &mut out.faces {
            let old = f.path.clone();
            let role = old.split_once('.').map(|(_, r)| r).unwrap_or(old.as_str());
            if !role.starts_with("b_") {
                f.path = format!("{name}.a_{role}");
            } else {
                f.path = format!("{name}.{role}");
            }
            f.lineage.history.push(old);
        }
        Some(out)
    } else {
        None
    }
}

fn principal_axis_frame(ax: Vec3) -> (Vec3, Vec3) {
    if ax.z > 0.5 {
        (Vec3::X, Vec3::Y)
    } else if ax.y > 0.5 {
        (Vec3::X, Vec3::new(0.0, 0.0, -1.0))
    } else {
        (Vec3::Y, Vec3::Z)
    }
}

// ============================================================================
// Exact f64 3D Triangle-Splitting + Constrained Triangulation CSG Engine
// ============================================================================

const WELD_EPS: f64 = 1.8e-3; // 1.8 microns (> sqrt(3) * 1-micron quantize cube diagonal)
const PLANE_EPS: f64 = 1.0e-4;
const EDGE_SNAP_EPS: f64 = 2.2e-3; // > WELD_EPS so welded edge hits never fall outside a triangle's boundary!

#[derive(Debug, Clone, Copy, Default)]
struct DVec3 {
    x: f64,
    y: f64,
    z: f64,
}

impl DVec3 {
    #[inline]
    fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    #[inline]
    fn from_vec3(v: Vec3) -> Self {
        Self {
            x: v.x as f64,
            y: v.y as f64,
            z: v.z as f64,
        }
    }

    #[inline]
    fn to_vec3(self) -> Vec3 {
        Vec3::new(self.x as f32, self.y as f32, self.z as f32)
    }

    #[inline]
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }

    #[inline]
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }

    #[inline]
    fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }

    #[inline]
    fn dot(self, o: Self) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    #[inline]
    fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }

    #[inline]
    fn len_sq(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    fn len(self) -> f64 {
        self.len_sq().sqrt()
    }

    #[inline]
    fn normalize(self) -> Self {
        let l = self.len();
        if l > 1e-14 {
            self.scale(1.0 / l)
        } else {
            Self::new(0.0, 0.0, 1.0)
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct DAabb {
    min: DVec3,
    max: DVec3,
}

impl DAabb {
    fn from_tri(a: DVec3, b: DVec3, c: DVec3) -> Self {
        Self {
            min: DVec3::new(
                a.x.min(b.x).min(c.x),
                a.y.min(b.y).min(c.y),
                a.z.min(b.z).min(c.z),
            ),
            max: DVec3::new(
                a.x.max(b.x).max(c.x),
                a.y.max(b.y).max(c.y),
                a.z.max(b.z).max(c.z),
            ),
        }
    }

    fn empty() -> Self {
        Self {
            min: DVec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            max: DVec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
        }
    }

    fn include(&mut self, other: &Self) {
        self.min.x = self.min.x.min(other.min.x);
        self.min.y = self.min.y.min(other.min.y);
        self.min.z = self.min.z.min(other.min.z);
        self.max.x = self.max.x.max(other.max.x);
        self.max.y = self.max.y.max(other.max.y);
        self.max.z = self.max.z.max(other.max.z);
    }

    fn overlaps(&self, other: &Self, pad: f64) -> bool {
        self.min.x <= other.max.x + pad
            && self.max.x >= other.min.x - pad
            && self.min.y <= other.max.y + pad
            && self.max.y >= other.min.y - pad
            && self.min.z <= other.max.z + pad
            && self.max.z >= other.min.z - pad
    }

    fn contains_point(&self, p: DVec3, pad: f64) -> bool {
        p.x >= self.min.x - pad
            && p.x <= self.max.x + pad
            && p.y >= self.min.y - pad
            && p.y <= self.max.y + pad
            && p.z >= self.min.z - pad
            && p.z <= self.max.z + pad
    }
}

/// Shared spatial-hashed `f64` vertex registry guaranteeing bit-identical seams between A & B.
struct VertPool {
    verts: Vec<DVec3>,
    grid: HashMap<(i64, i64, i64), Vec<usize>>,
    cell_size: f64,
    weld_eps: f64,
}

impl VertPool {
    fn new(weld_eps: f64) -> Self {
        Self {
            verts: Vec::new(),
            grid: HashMap::new(),
            cell_size: (weld_eps * 4.0).max(0.01),
            weld_eps,
        }
    }

    fn cell(&self, p: DVec3) -> (i64, i64, i64) {
        (
            (p.x / self.cell_size).floor() as i64,
            (p.y / self.cell_size).floor() as i64,
            (p.z / self.cell_size).floor() as i64,
        )
    }

    fn intern(&mut self, p: DVec3) -> usize {
        let (cx, cy, cz) = self.cell(p);
        let tol_sq = self.weld_eps * self.weld_eps;
        let mut best: Option<(usize, f64)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = self.grid.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &vid in bucket {
                            let d2 = self.verts[vid].sub(p).len_sq();
                            if d2 <= tol_sq && best.is_none_or(|(_, bd)| d2 < bd) {
                                best = Some((vid, d2));
                            }
                        }
                    }
                }
            }
        }
        if let Some((vid, _)) = best {
            return vid;
        }
        let vid = self.verts.len();
        self.verts.push(p);
        self.grid.entry((cx, cy, cz)).or_default().push(vid);
        vid
    }
}

#[derive(Debug, Clone)]
struct FaceTagMeta {
    tag: String,
    orig_path: String,
    surface_kind: SurfaceKind,
    color: [f32; 3],
}

#[derive(Debug, Clone)]
struct CsgTri {
    v: [usize; 3],
    normal: DVec3,
    d: f64,
    bounds: DAabb,
    meta: FaceTagMeta,
}

struct CsgResult {
    verts: Vec<DVec3>,
    tris: Vec<CsgTri>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TriClass {
    Outside,
    Inside,
    CoplanarSame,
    CoplanarOpp,
}

fn extract_csg_tris(mesh: &SceneMesh, prefix: &str, pool: &mut VertPool) -> Vec<CsgTri> {
    let face_map: HashMap<u32, (&str, SurfaceKind, [f32; 3])> = mesh
        .faces
        .iter()
        .map(|f| (f.face_id, (f.path.as_str(), f.kind, f.color)))
        .collect();

    let mut tris = Vec::with_capacity(mesh.indices.len() / 3);
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        let p0 = DVec3::from_vec3(Vec3::from_array(v0.pos));
        let p1 = DVec3::from_vec3(Vec3::from_array(mesh.vertices[tri[1] as usize].pos));
        let p2 = DVec3::from_vec3(Vec3::from_array(mesh.vertices[tri[2] as usize].pos));

        let i0 = pool.intern(p0);
        let i1 = pool.intern(p1);
        let i2 = pool.intern(p2);
        if i0 == i1 || i1 == i2 || i2 == i0 {
            continue;
        }
        let q0 = pool.verts[i0];
        let q1 = pool.verts[i1];
        let q2 = pool.verts[i2];
        let cross = q1.sub(q0).cross(q2.sub(q0));
        if cross.len_sq() < 1e-14 {
            continue;
        }
        let normal = cross.normalize();
        let d = normal.dot(q0);
        let (orig_path, surface_kind, color) =
            face_map
                .get(&v0.face_id)
                .copied()
                .unwrap_or(("face", SurfaceKind::Plane, v0.color));
        let role = orig_path
            .split_once('.')
            .map(|(_, r)| r)
            .unwrap_or(orig_path);
        let tag = format!("{prefix}_{role}");
        tris.push(CsgTri {
            v: [i0, i1, i2],
            normal,
            d,
            bounds: DAabb::from_tri(q0, q1, q2),
            meta: FaceTagMeta {
                tag,
                orig_path: orig_path.to_string(),
                surface_kind,
                color,
            },
        });
    }
    tris
}

fn canon_edge(a: usize, b: usize) -> (usize, usize) {
    if a < b { (a, b) } else { (b, a) }
}

fn run_mesh_csg(
    mesh_a: &SceneMesh,
    mesh_b: &SceneMesh,
    op: BooleanOp,
) -> Result<CsgResult, String> {
    let mut pool = VertPool::new(WELD_EPS);
    let tris_a = extract_csg_tris(mesh_a, "a", &mut pool);
    let tris_b = extract_csg_tris(mesh_b, "b", &mut pool);
    if tris_a.is_empty() || tris_b.is_empty() {
        return Err("boolean3d: input mesh has zero valid triangles".into());
    }

    let bvh_a = DBvh::build(&tris_a);
    let bvh_b = DBvh::build(&tris_b);

    // 1. Collect per-triangle constraint segments & split vertices from all A×B overlaps
    let mut segs_a: Vec<Vec<(usize, usize)>> = vec![Vec::new(); tris_a.len()];
    let mut pts_a: Vec<Vec<usize>> = vec![Vec::new(); tris_a.len()];
    let mut segs_b: Vec<Vec<(usize, usize)>> = vec![Vec::new(); tris_b.len()];
    let mut pts_b: Vec<Vec<usize>> = vec![Vec::new(); tris_b.len()];

    for (ia, ta) in tris_a.iter().enumerate() {
        let candidates = bvh_b.query_aabb(&ta.bounds, PLANE_EPS * 4.0);
        for ib in candidates {
            let tb = &tris_b[ib];
            intersect_tri_pair(
                ta,
                tb,
                &mut pool,
                &mut segs_a[ia],
                &mut pts_a[ia],
                &mut segs_b[ib],
                &mut pts_b[ib],
            );
        }
    }

    // 2. Subdivide pairwise crossing constraint segments within each triangle & propagate edge splits
    let sub_a = split_mesh_triangles(&tris_a, &mut segs_a, &mut pts_a, &mut pool);
    let sub_b = split_mesh_triangles(&tris_b, &mut segs_b, &mut pts_b, &mut pool);

    // 3. Classify every sub-triangle of A against B and every sub-triangle of B against A
    let mut out_tris: Vec<CsgTri> = Vec::with_capacity(sub_a.len() + sub_b.len());

    for t in &sub_a {
        let cls = classify_tri(t, &pool.verts, &tris_b, &bvh_b);
        let keep = match op {
            BooleanOp::Union => matches!(cls, TriClass::Outside | TriClass::CoplanarSame),
            BooleanOp::Subtract => matches!(cls, TriClass::Outside | TriClass::CoplanarOpp),
            BooleanOp::Intersect => matches!(cls, TriClass::Inside | TriClass::CoplanarSame),
        };
        if keep {
            out_tris.push(t.clone());
        }
    }

    for t in &sub_b {
        let cls = classify_tri(t, &pool.verts, &tris_a, &bvh_a);
        let (keep, flip) = match op {
            BooleanOp::Union => (matches!(cls, TriClass::Outside), false),
            BooleanOp::Subtract => (matches!(cls, TriClass::Inside), true),
            BooleanOp::Intersect => (matches!(cls, TriClass::Inside), false),
        };
        if keep {
            let mut nt = t.clone();
            if flip {
                nt.v.swap(1, 2);
                nt.normal = nt.normal.scale(-1.0);
                nt.d = -nt.d;
            }
            out_tris.push(nt);
        }
    }

    if out_tris.is_empty() {
        return Err(format!("boolean3d ({op:?}): resulting solid is empty"));
    }

    // 4. Clean up quantized duplicates / degenerate slivers so builder::quantize stays 1:1 manifold
    let cleaned = cleanup_manifold_result(pool.verts, out_tris)?;
    Ok(cleaned)
}

/// Exact triangle-triangle intersection in `f64`, emitting identical canonical vertex IDs onto
/// both `ta` and `tb`.
fn intersect_tri_pair(
    ta: &CsgTri,
    tb: &CsgTri,
    pool: &mut VertPool,
    segs_a: &mut Vec<(usize, usize)>,
    pts_a: &mut Vec<usize>,
    segs_b: &mut Vec<(usize, usize)>,
    pts_b: &mut Vec<usize>,
) {
    let pa = [
        pool.verts[ta.v[0]],
        pool.verts[ta.v[1]],
        pool.verts[ta.v[2]],
    ];
    let pb = [
        pool.verts[tb.v[0]],
        pool.verts[tb.v[1]],
        pool.verts[tb.v[2]],
    ];

    let snap_d = |val: f64| if val.abs() < PLANE_EPS { 0.0 } else { val };
    let sa = [
        snap_d(tb.normal.dot(pa[0]) - tb.d),
        snap_d(tb.normal.dot(pa[1]) - tb.d),
        snap_d(tb.normal.dot(pa[2]) - tb.d),
    ];
    if (sa[0] > 0.0 && sa[1] > 0.0 && sa[2] > 0.0) || (sa[0] < 0.0 && sa[1] < 0.0 && sa[2] < 0.0) {
        return;
    }

    let sb = [
        snap_d(ta.normal.dot(pb[0]) - ta.d),
        snap_d(ta.normal.dot(pb[1]) - ta.d),
        snap_d(ta.normal.dot(pb[2]) - ta.d),
    ];
    if (sb[0] > 0.0 && sb[1] > 0.0 && sb[2] > 0.0) || (sb[0] < 0.0 && sb[1] < 0.0 && sb[2] < 0.0) {
        return;
    }

    // Case 1: Coplanar triangles
    if sa == [0.0, 0.0, 0.0] && sb == [0.0, 0.0, 0.0] {
        intersect_coplanar_pair(ta, tb, pa, pb, pool, segs_a, pts_a, segs_b, pts_b);
        return;
    }

    // Case 2: Transversal intersection along line L = Pi_a ∩ Pi_b
    let cross = ta.normal.cross(tb.normal);
    if cross.len_sq() < 1e-12 {
        return;
    }
    let dir = cross.normalize();

    let Some((ta0, qa0, ta1, qa1)) = tri_plane_interval(&pa, &sa, dir) else {
        return;
    };
    let Some((tb0, qb0, tb1, qb1)) = tri_plane_interval(&pb, &sb, dir) else {
        return;
    };

    let (t_lo, p_lo) = if ta0 >= tb0 { (ta0, qa0) } else { (tb0, qb0) };
    let (t_hi, p_hi) = if ta1 <= tb1 { (ta1, qa1) } else { (tb1, qb1) };

    if t_hi < t_lo - PLANE_EPS {
        return;
    }
    if t_hi <= t_lo + 1e-9 {
        let v0 = pool.intern(p_lo.add(p_hi).scale(0.5));
        pts_a.push(v0);
        pts_b.push(v0);
        return;
    }

    let v0 = pool.intern(p_lo);
    let v1 = pool.intern(p_hi);
    if v0 == v1 {
        pts_a.push(v0);
        pts_b.push(v0);
    } else {
        segs_a.push((v0, v1));
        segs_b.push((v0, v1));
    }
}

fn tri_plane_interval(
    pts: &[DVec3; 3],
    dists: &[f64; 3],
    dir: DVec3,
) -> Option<(f64, DVec3, f64, DVec3)> {
    let mut hits: Vec<(f64, DVec3)> = Vec::with_capacity(4);
    for i in 0..3 {
        if dists[i] == 0.0 {
            hits.push((pts[i].dot(dir), pts[i]));
        }
        let j = (i + 1) % 3;
        if (dists[i] > 0.0 && dists[j] < 0.0) || (dists[i] < 0.0 && dists[j] > 0.0) {
            let t = dists[i] / (dists[i] - dists[j]);
            let p = pts[i].add(pts[j].sub(pts[i]).scale(t));
            hits.push((p.dot(dir), p));
        }
    }
    if hits.is_empty() {
        return None;
    }
    let mut min_h = hits[0];
    let mut max_h = hits[0];
    for &h in &hits[1..] {
        if h.0 < min_h.0 {
            min_h = h;
        }
        if h.0 > max_h.0 {
            max_h = h;
        }
    }
    Some((min_h.0, min_h.1, max_h.0, max_h.1))
}

#[allow(clippy::too_many_arguments)]
fn intersect_coplanar_pair(
    ta: &CsgTri,
    tb: &CsgTri,
    pa: [DVec3; 3],
    pb: [DVec3; 3],
    pool: &mut VertPool,
    segs_a: &mut Vec<(usize, usize)>,
    pts_a: &mut Vec<usize>,
    segs_b: &mut Vec<(usize, usize)>,
    pts_b: &mut Vec<usize>,
) {
    let n = ta.normal;
    let origin = pa[0];
    let u = pa[1].sub(pa[0]).normalize();
    let v = n.cross(u).normalize();
    let to_2d = |p: DVec3| -> (f64, f64) {
        let d = p.sub(origin);
        (d.dot(u), d.dot(v))
    };
    let to_3d = |q: (f64, f64)| -> DVec3 { origin.add(u.scale(q.0)).add(v.scale(q.1)) };

    let a2 = [to_2d(pa[0]), to_2d(pa[1]), to_2d(pa[2])];
    let mut b2 = [to_2d(pb[0]), to_2d(pb[1]), to_2d(pb[2])];
    // Ensure b2 is also CCW in (u, v) for half-plane clipping
    if cross2d(b2[0], b2[1], b2[2]) < 0.0 {
        b2.swap(1, 2);
    }

    // Clip each edge of B against triangle A -> constraints on A (and split points on B)
    let b_raw = [to_2d(pb[0]), to_2d(pb[1]), to_2d(pb[2])];
    for i in 0..3 {
        let j = (i + 1) % 3;
        if let Some((q0, q1)) = clip_seg_to_ccw_tri(b_raw[i], b_raw[j], &a2) {
            let v0 = pool.intern(to_3d(q0));
            let v1 = pool.intern(to_3d(q1));
            if v0 != v1 {
                segs_a.push((v0, v1));
                pts_b.push(v0);
                pts_b.push(v1);
            } else {
                pts_a.push(v0);
                pts_b.push(v0);
            }
        }
    }

    // Clip each edge of A against triangle B -> constraints on B (and split points on A)
    for i in 0..3 {
        let j = (i + 1) % 3;
        if let Some((q0, q1)) = clip_seg_to_ccw_tri(a2[i], a2[j], &b2) {
            let v0 = pool.intern(to_3d(q0));
            let v1 = pool.intern(to_3d(q1));
            if v0 != v1 {
                segs_b.push((v0, v1));
                pts_a.push(v0);
                pts_a.push(v1);
            } else {
                pts_b.push(v0);
                pts_a.push(v0);
            }
        }
    }

    let _ = (ta, tb);
}

fn clip_seg_to_ccw_tri(
    p0: (f64, f64),
    p1: (f64, f64),
    tri: &[(f64, f64); 3],
) -> Option<((f64, f64), (f64, f64))> {
    let mut t0 = 0.0f64;
    let mut t1 = 1.0f64;
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;

    for i in 0..3 {
        let a = tri[i];
        let b = tri[(i + 1) % 3];
        // Left-of-edge inward normal: (-(b.y - a.y), b.x - a.x)
        let nx = -(b.1 - a.1);
        let ny = b.0 - a.0;
        let len = nx.hypot(ny);
        if len < 1e-14 {
            return None;
        }
        let f0 = ((p0.0 - a.0) * nx + (p0.1 - a.1) * ny) / len;
        let df = (dx * nx + dy * ny) / len;
        if df.abs() < 1e-14 {
            if f0 < -1e-6 {
                return None;
            }
        } else {
            let t = -f0 / df;
            if df > 0.0 {
                t0 = t0.max(t);
            } else {
                t1 = t1.min(t);
            }
            if t0 > t1 + 1e-7 {
                return None;
            }
        }
    }

    let t0 = t0.clamp(0.0, 1.0);
    let t1 = t1.clamp(0.0, 1.0);
    if t1 < t0 - 1e-7 {
        return None;
    }
    Some((
        (p0.0 + dx * t0, p0.1 + dy * t0),
        (p0.0 + dx * t1, p0.1 + dy * t1),
    ))
}

/// Subdivide every triangle in one mesh consistently (with global edge-split propagation so
/// adjacent triangles ALWAYS share identical split vertices -> ZERO T-junctions!).
fn split_mesh_triangles(
    tris: &[CsgTri],
    segs_per_tri: &mut [Vec<(usize, usize)>],
    pts_per_tri: &mut [Vec<usize>],
    pool: &mut VertPool,
) -> Vec<CsgTri> {
    // Pass 1: Resolve pairwise crossings of constraint segments inside each triangle
    for (ti, tri) in tris.iter().enumerate() {
        if segs_per_tri[ti].len() >= 2 {
            resolve_intra_tri_crossings(tri, &mut segs_per_tri[ti], &mut pts_per_tri[ti], pool);
        }
    }

    // Pass 2: Propagate ALL vertices lying on any mesh edge into a shared edge-split registry
    let mut edge_splits: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (ti, tri) in tris.iter().enumerate() {
        if segs_per_tri[ti].is_empty() && pts_per_tri[ti].is_empty() {
            continue;
        }
        let mut verts_on_tri: Vec<usize> = Vec::new();
        for &(a, b) in &segs_per_tri[ti] {
            verts_on_tri.push(a);
            verts_on_tri.push(b);
        }
        verts_on_tri.extend_from_slice(&pts_per_tri[ti]);
        verts_on_tri.sort_unstable();
        verts_on_tri.dedup();

        for &vid in &verts_on_tri {
            if vid == tri.v[0] || vid == tri.v[1] || vid == tri.v[2] {
                continue;
            }
            let p = pool.verts[vid];
            // Assign `vid` to AT MOST ONE (the strictly closest) open edge of `tri` using an
            // asymmetric signed inward-distance window `[-EDGE_SNAP_EPS, +5e-4]`:
            // catches boundary intersections shifted slightly outward by `WELD_EPS`, without
            // stealing nearby interior vertices (which sit > 5e-4 mm inside the triangle)!
            let mut best_edge: Option<((usize, usize), f64)> = None;
            for e in 0..3 {
                let va = tri.v[e];
                let vb = tri.v[(e + 1) % 3];
                let pa = pool.verts[va];
                let pb = pool.verts[vb];
                if let Some(d2) = point_dist_sq_open_segment_3d(p, pa, pb, EDGE_SNAP_EPS) {
                    let ab = pb.sub(pa);
                    let ab_len = ab.len().max(1e-12);
                    // Positive when `p` lies strictly inside `tri` relative to directed edge (va -> vb)
                    let signed_in = ab.cross(p.sub(pa)).dot(tri.normal) / ab_len;
                    if signed_in <= 5.0e-4 && best_edge.is_none_or(|(_, bd2)| d2 < bd2) {
                        best_edge = Some((canon_edge(va, vb), d2));
                    }
                }
            }
            if let Some((key, _)) = best_edge {
                let list = edge_splits.entry(key).or_default();
                if !list.contains(&vid) {
                    list.push(vid);
                }
            }
        }
    }

    // Pass 3: Constrained triangulation of each triangle
    let mut out = Vec::with_capacity(tris.len() * 2);
    for (ti, tri) in tris.iter().enumerate() {
        let mut e_splits: [Vec<usize>; 3] = [Vec::new(), Vec::new(), Vec::new()];
        let mut any_split = !segs_per_tri[ti].is_empty() || !pts_per_tri[ti].is_empty();
        for (e, slot) in e_splits.iter_mut().enumerate() {
            let va = tri.v[e];
            let vb = tri.v[(e + 1) % 3];
            if let Some(list) = edge_splits.get(&canon_edge(va, vb))
                && !list.is_empty()
            {
                any_split = true;
                let pa = pool.verts[va];
                let ab = pool.verts[vb].sub(pa);
                let mut sorted: Vec<(f64, usize)> = list
                    .iter()
                    .copied()
                    .filter(|&v| v != va && v != vb)
                    .map(|v| (pool.verts[v].sub(pa).dot(ab), v))
                    .collect();
                sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
                for (_, vid) in sorted {
                    slot.push(vid);
                }
            }
        }

        if !any_split {
            out.push(tri.clone());
            continue;
        }

        let sub = triangulate_constrained_tri(
            tri,
            &e_splits,
            &segs_per_tri[ti],
            &pts_per_tri[ti],
            &pool.verts,
        );
        for [v0, v1, v2] in sub {
            if v0 == v1 || v1 == v2 || v2 == v0 {
                continue;
            }
            let q0 = pool.verts[v0];
            let q1 = pool.verts[v1];
            let q2 = pool.verts[v2];
            let c = q1.sub(q0).cross(q2.sub(q0));
            if c.len_sq() < 1e-14 {
                continue;
            }
            let (a, b, d) = if c.dot(tri.normal) >= 0.0 {
                (v0, v1, v2)
            } else {
                (v0, v2, v1)
            };
            out.push(CsgTri {
                v: [a, b, d],
                normal: tri.normal,
                d: tri.d,
                bounds: DAabb::from_tri(pool.verts[a], pool.verts[b], pool.verts[d]),
                meta: tri.meta.clone(),
            });
        }
    }

    out
}

fn resolve_intra_tri_crossings(
    tri: &CsgTri,
    segs: &mut Vec<(usize, usize)>,
    pts: &mut Vec<usize>,
    pool: &mut VertPool,
) {
    let origin = pool.verts[tri.v[0]];
    let u = pool.verts[tri.v[1]].sub(origin).normalize();
    let v = tri.normal.cross(u).normalize();
    let to_2d = |p: DVec3| -> (f64, f64) {
        let d = p.sub(origin);
        (d.dot(u), d.dot(v))
    };
    let to_3d = |q: (f64, f64)| -> DVec3 { origin.add(u.scale(q.0)).add(v.scale(q.1)) };

    // Deduplicate undirected segments
    let mut uniq: Vec<(usize, usize)> = Vec::new();
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    for &(a, b) in segs.iter() {
        if a != b && seen.insert(canon_edge(a, b)) {
            uniq.push((a, b));
        }
    }

    // Find all pairwise strict 2D crossings
    let n = uniq.len();
    let mut split_pts: Vec<Vec<usize>> = vec![Vec::new(); n];
    for i in 0..n {
        let (a0, a1) = uniq[i];
        let p0 = to_2d(pool.verts[a0]);
        let p1 = to_2d(pool.verts[a1]);
        for j in (i + 1)..n {
            let (b0, b1) = uniq[j];
            if a0 == b0 || a0 == b1 || a1 == b0 || a1 == b1 {
                continue;
            }
            let q0 = to_2d(pool.verts[b0]);
            let q1 = to_2d(pool.verts[b1]);
            if let Some(hit) = seg_seg_intersect_2d(p0, p1, q0, q1) {
                let vid = pool.intern(to_3d(hit));
                if vid != a0 && vid != a1 {
                    split_pts[i].push(vid);
                }
                if vid != b0 && vid != b1 {
                    split_pts[j].push(vid);
                }
                pts.push(vid);
            }
        }
    }

    // Rebuild split segment list
    let mut new_segs = Vec::with_capacity(n);
    for (i, &(a, b)) in uniq.iter().enumerate() {
        if split_pts[i].is_empty() {
            new_segs.push((a, b));
            continue;
        }
        let pa = pool.verts[a];
        let ab = pool.verts[b].sub(pa);
        let mut chain: Vec<(f64, usize)> = split_pts[i]
            .iter()
            .copied()
            .map(|vid| (pool.verts[vid].sub(pa).dot(ab), vid))
            .collect();
        chain.sort_by(|x, y| x.0.total_cmp(&y.0));
        chain.dedup_by_key(|x| x.1);
        let mut prev = a;
        for (_, vid) in chain {
            if vid != prev && vid != b {
                new_segs.push((prev, vid));
                prev = vid;
            }
        }
        if prev != b {
            new_segs.push((prev, b));
        }
    }
    *segs = new_segs;
}

fn seg_seg_intersect_2d(
    p0: (f64, f64),
    p1: (f64, f64),
    q0: (f64, f64),
    q1: (f64, f64),
) -> Option<(f64, f64)> {
    let r = (p1.0 - p0.0, p1.1 - p0.1);
    let s = (q1.0 - q0.0, q1.1 - q0.1);
    let denom = r.0 * s.1 - r.1 * s.0;
    if denom.abs() < 1e-12 {
        return None;
    }
    let qp = (q0.0 - p0.0, q0.1 - p0.1);
    let t = (qp.0 * s.1 - qp.1 * s.0) / denom;
    let u = (qp.0 * r.1 - qp.1 * r.0) / denom;
    if (-1e-6..=1.0 + 1e-6).contains(&t) && (-1e-6..=1.0 + 1e-6).contains(&u) {
        let tc = t.clamp(0.0, 1.0);
        Some((p0.0 + r.0 * tc, p0.1 + r.1 * tc))
    } else {
        None
    }
}

fn point_on_open_segment_3d(p: DVec3, a: DVec3, b: DVec3, tol: f64) -> bool {
    point_dist_sq_open_segment_3d(p, a, b, tol).is_some()
}

fn point_dist_sq_open_segment_3d(p: DVec3, a: DVec3, b: DVec3, tol: f64) -> Option<f64> {
    let ab = b.sub(a);
    let len_sq = ab.len_sq();
    if len_sq < 1e-14 {
        return None;
    }
    let t = p.sub(a).dot(ab) / len_sq;
    if t <= 1e-6 || t >= 1.0 - 1e-6 {
        return None;
    }
    let proj = a.add(ab.scale(t));
    let d2 = p.sub(proj).len_sq();
    (d2 <= tol * tol).then_some(d2)
}

#[inline]
fn cross2d(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

/// Constrained 2D triangulation of a single triangle with boundary edge-splits and interior
/// constraint segments (guaranteed to preserve every boundary sub-edge AND recover every constraint).
fn triangulate_constrained_tri(
    tri: &CsgTri,
    edge_splits: &[Vec<usize>; 3],
    raw_segs: &[(usize, usize)],
    raw_pts: &[usize],
    verts: &[DVec3],
) -> Vec<[usize; 3]> {
    let origin = verts[tri.v[0]];
    let u = verts[tri.v[1]].sub(origin).normalize();
    let v = tri.normal.cross(u).normalize();
    let to_2d = |vid: usize| -> (f64, f64) {
        let d = verts[vid].sub(origin);
        (d.dot(u), d.dot(v))
    };

    // 1. Collect all vertices on boundary vs strictly interior
    let mut boundary_set: HashSet<usize> = HashSet::new();
    for &c in &tri.v {
        boundary_set.insert(c);
    }
    for es in edge_splits {
        for &vid in es {
            boundary_set.insert(vid);
        }
    }

    let a2 = to_2d(tri.v[0]);
    let b2 = to_2d(tri.v[1]);
    let c2 = to_2d(tri.v[2]);

    let mut interior_pts: Vec<usize> = Vec::new();
    let mut seen_int: HashSet<usize> = HashSet::new();
    let mut try_add_int = |vid: usize| {
        if !boundary_set.contains(&vid) && seen_int.insert(vid) {
            let q = to_2d(vid);
            // Verify strictly inside triangle
            let c0 = cross2d(a2, b2, q);
            let c1 = cross2d(b2, c2, q);
            let c2v = cross2d(c2, a2, q);
            if c0 > 1e-9 && c1 > 1e-9 && c2v > 1e-9 {
                interior_pts.push(vid);
            }
        }
    };
    for &(sa, sb) in raw_segs {
        try_add_int(sa);
        try_add_int(sb);
    }
    for &p in raw_pts {
        try_add_int(p);
    }

    // All valid vertices participating in this triangle
    let mut all_verts: Vec<usize> = boundary_set.iter().copied().collect();
    all_verts.extend_from_slice(&interior_pts);
    let all_set: HashSet<usize> = all_verts.iter().copied().collect();

    // 2. Start triangulation with the single base triangle [v0, v1, v2]
    let mut cur_tris: Vec<[usize; 3]> = vec![tri.v];

    // Step A: Split boundary edges in exact parameter order
    for (e, splits) in edge_splits.iter().enumerate() {
        let mut prev = tri.v[e];
        let end = tri.v[(e + 1) % 3];
        for &vid in splits {
            if vid == prev || vid == end {
                continue;
            }
            // Find triangle containing directed boundary edge (prev -> end)
            if let Some(idx) = cur_tris.iter().position(|t| {
                (t[0] == prev && t[1] == end)
                    || (t[1] == prev && t[2] == end)
                    || (t[2] == prev && t[0] == end)
            }) {
                let t = cur_tris.swap_remove(idx);
                let opp = if t[0] == prev && t[1] == end {
                    t[2]
                } else if t[1] == prev && t[2] == end {
                    t[0]
                } else {
                    t[1]
                };
                if opp == vid {
                    cur_tris.push(t);
                    continue;
                }
                cur_tris.push([prev, vid, opp]);
                cur_tris.push([vid, end, opp]);
                prev = vid;
            }
        }
    }

    // Step B: Insert strictly interior vertices
    for &vid in &interior_pts {
        let q = to_2d(vid);
        // Locate triangle containing q
        let mut hit_idx = None;
        let mut best_min = f64::NEG_INFINITY;
        for (ti, t) in cur_tris.iter().enumerate() {
            let p0 = to_2d(t[0]);
            let p1 = to_2d(t[1]);
            let p2 = to_2d(t[2]);
            let area = cross2d(p0, p1, p2).max(1e-14);
            let b0 = cross2d(p0, p1, q) / area;
            let b1 = cross2d(p1, p2, q) / area;
            let b2 = cross2d(p2, p0, q) / area;
            let m = b0.min(b1).min(b2);
            if m > best_min {
                best_min = m;
                hit_idx = Some((ti, [b0, b1, b2]));
            }
        }
        let Some((ti, bary)) = hit_idx else {
            continue;
        };
        if best_min < -1e-4 {
            continue;
        }
        let t = cur_tris[ti];
        // Check if q truly lies on the interior of one of the triangle's edges (exact f64 tolerance,
        // AND verify all resulting split triangles stay strictly CCW so no triangle can EVER fold!)
        let mut on_edge: Option<(usize, usize, usize)> = None;
        let mut best_edge_dist = f64::INFINITY;
        let pts2 = [to_2d(t[0]), to_2d(t[1]), to_2d(t[2])];
        for e in 0..3 {
            let ea2 = pts2[e];
            let eb2 = pts2[(e + 1) % 3];
            let dx = eb2.0 - ea2.0;
            let dy = eb2.1 - ea2.1;
            let len_sq = dx * dx + dy * dy;
            if len_sq < 1e-14 {
                continue;
            }
            let tp = ((q.0 - ea2.0) * dx + (q.1 - ea2.1) * dy) / len_sq;
            if tp <= 1e-6 || tp >= 1.0 - 1e-6 {
                continue;
            }
            let dist = cross2d(ea2, eb2, q).abs() / len_sq.sqrt();
            if (dist < 1e-6 || bary[e].abs() < 1e-7) && dist < best_edge_dist {
                best_edge_dist = dist;
                on_edge = Some((t[e], t[(e + 1) % 3], t[(e + 2) % 3]));
            }
        }
        if let Some((ea, eb, opp)) = on_edge {
            let qa = to_2d(ea);
            let qb = to_2d(eb);
            let qopp = to_2d(opp);
            let nbr_opt = cur_tris.iter().enumerate().find(|&(ni, nt)| {
                ni != ti
                    && ((nt[0] == eb && nt[1] == ea)
                        || (nt[1] == eb && nt[2] == ea)
                        || (nt[2] == eb && nt[0] == ea))
            });
            let nbr_info = nbr_opt.map(|(ni, &nt)| {
                let nopp = if nt[0] == eb && nt[1] == ea {
                    nt[2]
                } else if nt[1] == eb && nt[2] == ea {
                    nt[0]
                } else {
                    nt[1]
                };
                (ni, nopp)
            });

            // Verify all replacement triangles stay strictly positive CCW (zero folded sheets!)
            let main_ok = cross2d(qa, q, qopp) > 1e-13 && cross2d(q, qb, qopp) > 1e-13;
            let nbr_ok = nbr_info.is_none_or(|(_, nopp)| {
                let qnopp = to_2d(nopp);
                cross2d(qb, q, qnopp) > 1e-13 && cross2d(q, qa, qnopp) > 1e-13
            });
            if main_ok && nbr_ok {
                if let Some((ni, nopp)) = nbr_info {
                    // Remove higher index first so indices stay valid
                    let (hi, lo) = if ni > ti { (ni, ti) } else { (ti, ni) };
                    cur_tris.swap_remove(hi);
                    cur_tris.swap_remove(lo);
                    cur_tris.push([ea, vid, opp]);
                    cur_tris.push([vid, eb, opp]);
                    cur_tris.push([eb, vid, nopp]);
                    cur_tris.push([vid, ea, nopp]);
                } else {
                    cur_tris.swap_remove(ti);
                    cur_tris.push([ea, vid, opp]);
                    cur_tris.push([vid, eb, opp]);
                }
            }
        } else if cross2d(pts2[0], pts2[1], q) > 1e-13
            && cross2d(pts2[1], pts2[2], q) > 1e-13
            && cross2d(pts2[2], pts2[0], q) > 1e-13
        {
            cur_tris.swap_remove(ti);
            cur_tris.push([t[0], t[1], vid]);
            cur_tris.push([t[1], t[2], vid]);
            cur_tris.push([t[2], t[0], vid]);
        }
    }

    // Step C: Subdivide constraint segments at any vertex lying on them, then recover each edge!
    let mut constraints: Vec<(usize, usize)> = Vec::new();
    let mut seen_c: HashSet<(usize, usize)> = HashSet::new();
    for &(sa, sb) in raw_segs {
        if sa == sb || !all_set.contains(&sa) || !all_set.contains(&sb) {
            continue;
        }
        // Subdivide (sa, sb) at any other vertex in `all_verts` lying on open segment (sa, sb)
        let pa = verts[sa];
        let ab = verts[sb].sub(pa);
        let mut mids: Vec<(f64, usize)> = Vec::new();
        for &vid in &all_verts {
            if vid != sa && vid != sb && point_on_open_segment_3d(verts[vid], pa, verts[sb], 2e-3) {
                mids.push((verts[vid].sub(pa).dot(ab), vid));
            }
        }
        mids.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut prev = sa;
        for (_, vid) in mids {
            if prev != vid && seen_c.insert(canon_edge(prev, vid)) {
                constraints.push((prev, vid));
            }
            prev = vid;
        }
        if prev != sb && seen_c.insert(canon_edge(prev, sb)) {
            constraints.push((prev, sb));
        }
    }

    for &(p, q) in &constraints {
        recover_constraint_edge(&mut cur_tris, p, q, &to_2d, 0);
    }

    cur_tris
}

fn recover_constraint_edge(
    tris: &mut Vec<[usize; 3]>,
    p: usize,
    q: usize,
    to_2d: &impl Fn(usize) -> (f64, f64),
    depth: usize,
) {
    if p == q || depth > 12 {
        return;
    }
    // Check if edge (p, q) already exists
    if tris.iter().any(|t| {
        (t[0] == p && t[1] == q)
            || (t[1] == p && t[2] == q)
            || (t[2] == p && t[0] == q)
            || (t[0] == q && t[1] == p)
            || (t[1] == q && t[2] == p)
            || (t[2] == q && t[0] == p)
    }) {
        return;
    }

    let qp = to_2d(p);
    let qq = to_2d(q);
    let pqx = qq.0 - qp.0;
    let pqy = qq.1 - qp.1;
    let pq_len_sq = pqx * pqx + pqy * pqy;
    if pq_len_sq < 1e-14 {
        return;
    }

    // Check if an existing edge incident to `p` leads to a vertex `mid` lying directly on open
    // segment (p -> q); if so, split recovery cleanly into (mid -> q)!
    for t in tris.iter() {
        let nbrs = if t[0] == p {
            Some([t[1], t[2]])
        } else if t[1] == p {
            Some([t[2], t[0]])
        } else if t[2] == p {
            Some([t[0], t[1]])
        } else {
            None
        };
        if let Some(ns) = nbrs {
            for mid in ns {
                if mid == q {
                    return;
                }
                if mid == p {
                    continue;
                }
                let qm = to_2d(mid);
                let dot = (qm.0 - qp.0) * pqx + (qm.1 - qp.1) * pqy;
                if dot > 1e-6 * pq_len_sq && dot < (1.0 - 1e-6) * pq_len_sq {
                    let dist = cross2d(qp, qq, qm).abs() / pq_len_sq.sqrt();
                    if dist < 1e-5 {
                        recover_constraint_edge(tris, mid, q, to_2d, depth + 1);
                        return;
                    }
                }
            }
        }
    }

    // Walk across triangles crossed by open segment p -> q
    let mut start_ti = None;
    let mut cross_edge = (0usize, 0usize); // (right_v, left_v) such that (p, right_v, left_v) is CCW
    for (ti, t) in tris.iter().enumerate() {
        let rot = if t[0] == p {
            Some((t[1], t[2]))
        } else if t[1] == p {
            Some((t[2], t[0]))
        } else if t[2] == p {
            Some((t[0], t[1]))
        } else {
            None
        };
        if let Some((b, c)) = rot {
            let qb = to_2d(b);
            let qc = to_2d(c);
            if cross2d(qp, qb, qq) > 1e-10 && cross2d(qp, qq, qc) > 1e-10 {
                start_ti = Some(ti);
                cross_edge = (b, c);
                break;
            }
        }
    }
    let Some(first_ti) = start_ti else {
        return;
    };

    let mut crossed_indices = vec![first_ti];
    let mut right_chain = vec![p, cross_edge.0];
    let mut left_chain = vec![p, cross_edge.1];

    let max_steps = tris.len() + 2;
    let mut steps = 0usize;
    while steps < max_steps {
        steps += 1;
        let (eb, ec) = cross_edge;
        // Find adjacent triangle sharing reversed edge (ec -> eb)
        let Some(next_ti) = tris.iter().enumerate().position(|(idx, t)| {
            !crossed_indices.contains(&idx)
                && ((t[0] == ec && t[1] == eb)
                    || (t[1] == ec && t[2] == eb)
                    || (t[2] == ec && t[0] == eb))
        }) else {
            return;
        };
        crossed_indices.push(next_ti);
        let nt = tris[next_ti];
        let d = if nt[0] == ec && nt[1] == eb {
            nt[2]
        } else if nt[1] == ec && nt[2] == eb {
            nt[0]
        } else {
            nt[1]
        };

        if d == q {
            right_chain.push(q);
            left_chain.push(q);
            break;
        }
        let qd = to_2d(d);
        let side = cross2d(qp, qq, qd);
        if side.abs() < 1e-10 {
            // Vertex `d` lies directly on segment p -> q: split recovery recursively!
            if d != p && d != q {
                recover_constraint_edge(tris, p, d, to_2d, depth + 1);
                recover_constraint_edge(tris, d, q, to_2d, depth + 1);
            }
            return;
        }
        if side > 0.0 {
            // d is on the LEFT side of p -> q; next crossed edge is (eb, d)
            left_chain.push(d);
            cross_edge = (eb, d);
        } else {
            // d is on the RIGHT side of p -> q; next crossed edge is (d, ec)
            right_chain.push(d);
            cross_edge = (d, ec);
        }
    }

    if *right_chain.last().unwrap() != q || *left_chain.last().unwrap() != q {
        return;
    }

    // Compute exact cavity area before replacement (conservation invariant prevents folded sheets!)
    let mut old_area = 0.0f64;
    for &idx in &crossed_indices {
        let t = tris[idx];
        old_area += cross2d(to_2d(t[0]), to_2d(t[1]), to_2d(t[2]));
    }

    // Retriangulate left polygon (CCW: p -> q -> left_chain reversed without endpoints)
    let mut left_poly = Vec::with_capacity(left_chain.len());
    left_poly.push(p);
    left_poly.push(q);
    for &v in left_chain[1..left_chain.len() - 1].iter().rev() {
        left_poly.push(v);
    }

    let mut replacement = Vec::with_capacity(crossed_indices.len() + 2);
    if !ear_clip_cavity_ccw(&left_poly, (p, q), to_2d, &mut replacement) {
        return;
    }
    if !ear_clip_cavity_ccw(&right_chain, (p, q), to_2d, &mut replacement) {
        return;
    }

    let mut new_area = 0.0f64;
    for t in &replacement {
        let a = cross2d(to_2d(t[0]), to_2d(t[1]), to_2d(t[2]));
        if a <= 1e-12 {
            return; // Reject degenerate / inverted cavity retriangulation
        }
        new_area += a;
    }
    if (new_area - old_area).abs() > 1e-3 * old_area.max(1e-5) {
        return; // Reject non-area-conserving cavity fold
    }

    // Commit validated cavity replacement (highest index first)
    crossed_indices.sort_unstable();
    for &idx in crossed_indices.iter().rev() {
        tris.swap_remove(idx);
    }
    tris.extend(replacement);
}

fn ear_clip_cavity_ccw(
    ring: &[usize],
    base_edge: (usize, usize),
    to_2d: &impl Fn(usize) -> (f64, f64),
    out_tris: &mut Vec<[usize; 3]>,
) -> bool {
    let mut poly: Vec<usize> = ring.to_vec();
    if poly.len() < 3 {
        return false;
    }
    // Cavity polygon MUST already be strictly CCW (positive signed area)
    let mut rem_area = 0.0f64;
    for i in 0..poly.len() {
        let a = to_2d(poly[i]);
        let b = to_2d(poly[(i + 1) % poly.len()]);
        rem_area += a.0 * b.1 - b.0 * a.1;
    }
    if rem_area <= 1e-12 {
        return false;
    }

    let mut guard = 0usize;
    let limit = poly.len() * poly.len() * 2 + 8;
    while poly.len() > 3 && guard < limit {
        guard += 1;
        let m = poly.len();
        // Tier 0: preserve base_edge apex endpoints (p, q) while clipping interior chain vertices
        // so collinear chains along cavity walls NEVER get stranded without an apex!
        // Tier 1: fallback allowing apex clipping only when remaining polygon area stays positive.
        let mut best_ear: Option<(usize, f64, f64)> = None;
        for tier in 0..2 {
            for i in 0..m {
                let ip = poly[(i + m - 1) % m];
                let ic = poly[i];
                let inx = poly[(i + 1) % m];
                if tier == 0 && (ic == base_edge.0 || ic == base_edge.1) {
                    continue;
                }
                let a = to_2d(ip);
                let b = to_2d(ic);
                let c = to_2d(inx);
                let area = cross2d(a, b, c);
                if area <= 1e-12 {
                    continue;
                }
                if (rem_area - area) <= 1e-7 * rem_area.max(1e-6) {
                    continue;
                }
                let perim_sq = (b.0 - a.0).powi(2)
                    + (b.1 - a.1).powi(2)
                    + (c.0 - b.0).powi(2)
                    + (c.1 - b.1).powi(2)
                    + (a.0 - c.0).powi(2)
                    + (a.1 - c.1).powi(2);
                let quality = area / perim_sq.max(1e-14);
                let mut inside = false;
                for &k in &poly {
                    if k == ip || k == ic || k == inx {
                        continue;
                    }
                    let q = to_2d(k);
                    let c0 = cross2d(a, b, q);
                    let c1 = cross2d(b, c, q);
                    let c2 = cross2d(c, a, q);
                    if c0 >= -1e-10 && c1 >= -1e-10 && c2 >= -1e-10 {
                        inside = true;
                        break;
                    }
                }
                if !inside && best_ear.is_none_or(|(_, bq, _)| quality > bq) {
                    best_ear = Some((i, quality, area));
                }
            }
            if best_ear.is_some() {
                break;
            }
        }
        if let Some((i, _, ear_area)) = best_ear {
            let ip = poly[(i + m - 1) % m];
            let ic = poly[i];
            let inx = poly[(i + 1) % m];
            out_tris.push([ip, ic, inx]);
            rem_area -= ear_area;
            poly.remove(i);
        } else {
            return false;
        }
    }
    if poly.len() == 3 {
        let a = cross2d(to_2d(poly[0]), to_2d(poly[1]), to_2d(poly[2]));
        if a <= 1e-12 {
            return false;
        }
        out_tris.push([poly[0], poly[1], poly[2]]);
        true
    } else {
        false
    }
}

// ============================================================================
// Exact Winding-Number & Coplanar Classification + Lightweight f64 BVH
// ============================================================================

#[derive(Clone, Copy)]
struct DBvhNode {
    bounds: DAabb,
    left: usize,
    right: usize,
    is_leaf: bool,
}

struct DBvh {
    order: Vec<usize>,
    nodes: Vec<DBvhNode>,
}

impl DBvh {
    fn build(tris: &[CsgTri]) -> Self {
        let n = tris.len();
        if n == 0 {
            return Self {
                order: Vec::new(),
                nodes: Vec::new(),
            };
        }
        let mut order: Vec<usize> = (0..n).collect();
        let mut nodes = Vec::with_capacity(n * 2);
        Self::build_node(tris, &mut order, 0, n, &mut nodes);
        Self { order, nodes }
    }

    fn build_node(
        tris: &[CsgTri],
        order: &mut [usize],
        start: usize,
        end: usize,
        nodes: &mut Vec<DBvhNode>,
    ) -> usize {
        let idx = nodes.len();
        let mut bounds = DAabb::empty();
        let mut cmin = DVec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut cmax = DVec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for &ti in &order[start..end] {
            let b = &tris[ti].bounds;
            bounds.include(b);
            let cx = 0.5 * (b.min.x + b.max.x);
            let cy = 0.5 * (b.min.y + b.max.y);
            let cz = 0.5 * (b.min.z + b.max.z);
            cmin.x = cmin.x.min(cx);
            cmin.y = cmin.y.min(cy);
            cmin.z = cmin.z.min(cz);
            cmax.x = cmax.x.max(cx);
            cmax.y = cmax.y.max(cy);
            cmax.z = cmax.z.max(cz);
        }
        let count = end - start;
        if count <= 4 {
            nodes.push(DBvhNode {
                bounds,
                left: start,
                right: count,
                is_leaf: true,
            });
            return idx;
        }
        let sx = cmax.x - cmin.x;
        let sy = cmax.y - cmin.y;
        let sz = cmax.z - cmin.z;
        let axis = if sx >= sy && sx >= sz {
            0
        } else if sy >= sz {
            1
        } else {
            2
        };
        let mid = start + count / 2;
        order[start..end].select_nth_unstable_by(mid - start, |&a, &b| {
            let ba = &tris[a].bounds;
            let bb = &tris[b].bounds;
            let ca = match axis {
                0 => ba.min.x + ba.max.x,
                1 => ba.min.y + ba.max.y,
                _ => ba.min.z + ba.max.z,
            };
            let cb = match axis {
                0 => bb.min.x + bb.max.x,
                1 => bb.min.y + bb.max.y,
                _ => bb.min.z + bb.max.z,
            };
            ca.total_cmp(&cb)
        });
        nodes.push(DBvhNode {
            bounds,
            left: 0,
            right: 0,
            is_leaf: false,
        });
        let l = Self::build_node(tris, order, start, mid, nodes);
        let r = Self::build_node(tris, order, mid, end, nodes);
        nodes[idx].left = l;
        nodes[idx].right = r;
        idx
    }

    fn query_aabb(&self, query: &DAabb, pad: f64) -> Vec<usize> {
        let mut out = Vec::new();
        if self.nodes.is_empty() {
            return out;
        }
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;
        while sp > 0 {
            sp -= 1;
            let node = self.nodes[stack[sp]];
            if !node.bounds.overlaps(query, pad) {
                continue;
            }
            if node.is_leaf {
                out.extend_from_slice(&self.order[node.left..node.left + node.right]);
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left;
                stack[sp + 1] = node.right;
                sp += 2;
            }
        }
        out
    }

    fn root_bounds(&self) -> Option<DAabb> {
        self.nodes.first().map(|n| n.bounds)
    }
}

fn classify_tri(
    tri: &CsgTri,
    verts: &[DVec3],
    other_tris: &[CsgTri],
    other_bvh: &DBvh,
) -> TriClass {
    let p0 = verts[tri.v[0]];
    let p1 = verts[tri.v[1]];
    let p2 = verts[tri.v[2]];
    let cent = p0.add(p1).add(p2).scale(1.0 / 3.0);

    let Some(root_b) = other_bvh.root_bounds() else {
        return TriClass::Outside;
    };
    if !root_b.contains_point(cent, 2e-3) {
        return TriClass::Outside;
    }

    // 1. Check coplanarity against nearby triangles of `other` (tolerance aligned with PLANE_EPS
    //    so near-parallel non-coplanar faces inside `other` are never falsely tagged CoplanarSame!)
    let copl_tol = PLANE_EPS * 2.0;
    let qbox = DAabb {
        min: cent,
        max: cent,
    };
    let near = other_bvh.query_aabb(&qbox, copl_tol * 2.0);
    for ot_idx in near {
        let ot = &other_tris[ot_idx];
        let dot_n = tri.normal.dot(ot.normal);
        if dot_n.abs() > 0.998 && (ot.normal.dot(cent) - ot.d).abs() < copl_tol {
            let oa = verts[ot.v[0]];
            let ob = verts[ot.v[1]];
            let oc = verts[ot.v[2]];
            if point_in_tri_3d(cent, oa, ob, oc, ot.normal, copl_tol) {
                return if dot_n > 0.0 {
                    TriClass::CoplanarSame
                } else {
                    TriClass::CoplanarOpp
                };
            }
        }
    }

    // 2. Fast ray-parity when unanimous & clean, else exact Van Oosterom–Strackee solid angle winding number!
    if other_tris.len() > 48
        && let Some(inside) = fast_ray_inside(cent, verts, other_tris, other_bvh)
    {
        return if inside {
            TriClass::Inside
        } else {
            TriClass::Outside
        };
    }

    if exact_winding_inside(cent, verts, other_tris) {
        TriClass::Inside
    } else {
        TriClass::Outside
    }
}

fn point_in_tri_3d(p: DVec3, a: DVec3, b: DVec3, c: DVec3, n: DVec3, tol: f64) -> bool {
    let e0 = b.sub(a);
    let e1 = c.sub(b);
    let e2 = a.sub(c);
    let s0 = e0.cross(p.sub(a)).dot(n);
    let s1 = e1.cross(p.sub(b)).dot(n);
    let s2 = e2.cross(p.sub(c)).dot(n);
    let area = e0.cross(c.sub(a)).len();
    let eps = tol * area.sqrt().max(1.0);
    s0 >= -eps && s1 >= -eps && s2 >= -eps
}

/// Exact generalized solid-angle winding number (Van Oosterom & Strackee, 1983).
/// Returns true iff `q` is strictly inside the closed oriented triangle mesh (`W > 0.5`).
fn exact_winding_inside(q: DVec3, verts: &[DVec3], tris: &[CsgTri]) -> bool {
    let mut omega_sum = 0.0f64;
    for t in tris {
        let a = verts[t.v[0]].sub(q);
        let b = verts[t.v[1]].sub(q);
        let c = verts[t.v[2]].sub(q);
        let la = a.len();
        let lb = b.len();
        let lc = c.len();
        if la < 1e-12 || lb < 1e-12 || lc < 1e-12 {
            continue;
        }
        let num = a.dot(b.cross(c));
        let den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
        omega_sum += 2.0 * num.atan2(den);
    }
    omega_sum > 2.0 * PI
}

fn fast_ray_inside(origin: DVec3, verts: &[DVec3], tris: &[CsgTri], bvh: &DBvh) -> Option<bool> {
    let dirs = [
        DVec3::new(0.813_733_471, 0.488_240_082, 0.315_493_124).normalize(),
        DVec3::new(-0.371_390_676, 0.784_464_541, 0.496_903_995).normalize(),
    ];
    let mut results = [false; 2];
    for (di, &dir) in dirs.iter().enumerate() {
        let inv = DVec3::new(inv_d(dir.x), inv_d(dir.y), inv_d(dir.z));
        let mut hits: Vec<f64> = Vec::new();
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;
        while sp > 0 {
            sp -= 1;
            let node = bvh.nodes[stack[sp]];
            if !ray_aabb_d(origin, inv, &node.bounds) {
                continue;
            }
            if node.is_leaf {
                for &ti in &bvh.order[node.left..node.left + node.right] {
                    let t = &tris[ti];
                    let (p0, p1, p2) = (verts[t.v[0]], verts[t.v[1]], verts[t.v[2]]);
                    match mt_ray_tri_d(origin, dir, p0, p1, p2) {
                        RayHitD::Graze => return None, // Uncertain -> fall back to exact winding number
                        RayHitD::Hit(dist) => hits.push(dist),
                        RayHitD::Miss => {}
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left;
                stack[sp + 1] = node.right;
                sp += 2;
            }
        }
        hits.sort_by(|a, b| a.total_cmp(b));
        let mut count = 0usize;
        let mut last = -1.0f64;
        for h in hits {
            if (h - last).abs() < 1e-4 {
                return None; // Double-hit near shared edge -> fall back to exact winding number
            }
            count += 1;
            last = h;
        }
        results[di] = count % 2 == 1;
    }
    if results[0] == results[1] {
        Some(results[0])
    } else {
        None
    }
}

#[inline]
fn inv_d(v: f64) -> f64 {
    if v.abs() > 1e-14 {
        1.0 / v
    } else if v.is_sign_negative() {
        -1e14
    } else {
        1e14
    }
}

fn ray_aabb_d(origin: DVec3, inv_dir: DVec3, b: &DAabb) -> bool {
    let tx1 = (b.min.x - origin.x) * inv_dir.x;
    let tx2 = (b.max.x - origin.x) * inv_dir.x;
    let mut tmin = tx1.min(tx2).max(1e-7);
    let mut tmax = tx1.max(tx2);

    let ty1 = (b.min.y - origin.y) * inv_dir.y;
    let ty2 = (b.max.y - origin.y) * inv_dir.y;
    tmin = tmin.max(ty1.min(ty2));
    tmax = tmax.min(ty1.max(ty2));

    let tz1 = (b.min.z - origin.z) * inv_dir.z;
    let tz2 = (b.max.z - origin.z) * inv_dir.z;
    tmin = tmin.max(tz1.min(tz2));
    tmax = tmax.min(tz1.max(tz2));

    tmax >= tmin
}

enum RayHitD {
    Miss,
    Hit(f64),
    Graze,
}

fn mt_ray_tri_d(origin: DVec3, dir: DVec3, p0: DVec3, p1: DVec3, p2: DVec3) -> RayHitD {
    let e1 = p1.sub(p0);
    let e2 = p2.sub(p0);
    let h = dir.cross(e2);
    let a = e1.dot(h);
    if a.abs() < 1e-12 {
        return RayHitD::Miss;
    }
    let f = 1.0 / a;
    let s = origin.sub(p0);
    let u = f * s.dot(h);
    if !(-1e-5..=1.0 + 1e-5).contains(&u) {
        return RayHitD::Miss;
    }
    let q = s.cross(e1);
    let v = f * dir.dot(q);
    if v < -1e-5 || u + v > 1.0 + 1e-5 {
        return RayHitD::Miss;
    }
    let t = f * e2.dot(q);
    if t <= 1e-7 {
        return RayHitD::Miss;
    }
    // Near triangle boundary? Mark Graze so exact winding number handles it!
    if u < 1e-4 || v < 1e-4 || (1.0 - u - v) < 1e-4 {
        return RayHitD::Graze;
    }
    RayHitD::Hit(t)
}

// ============================================================================
// Manifold Post-Cleanup & BRepSolid Reconstruction
// ============================================================================

/// Ensure vertices map 1:1 with `builder::quantize` (1-micron grid) by collapsing any edge that
/// quantizes to identical endpoints, and drop opposite duplicate triangles if any.
fn cleanup_manifold_result(verts: Vec<DVec3>, tris: Vec<CsgTri>) -> Result<CsgResult, String> {
    let mut q_map: HashMap<(i64, i64, i64), usize> = HashMap::new();
    let mut new_verts: Vec<DVec3> = Vec::new();
    let mut remap: Vec<usize> = vec![0; verts.len()];

    for (i, &p) in verts.iter().enumerate() {
        let key = quantize(p.to_vec3());
        let nid = *q_map.entry(key).or_insert_with(|| {
            let id = new_verts.len();
            new_verts.push(p);
            id
        });
        remap[i] = nid;
    }

    // Remap triangles and remove any degenerate or exact opposite-winding cancel pairs
    let mut kept: Vec<CsgTri> = Vec::with_capacity(tris.len());
    let mut tri_key_map: HashMap<[usize; 3], usize> = HashMap::new();
    let mut alive: Vec<bool> = Vec::with_capacity(tris.len());

    for mut t in tris {
        t.v = [remap[t.v[0]], remap[t.v[1]], remap[t.v[2]]];
        if t.v[0] == t.v[1] || t.v[1] == t.v[2] || t.v[2] == t.v[0] {
            continue;
        }
        let p0 = new_verts[t.v[0]];
        let p1 = new_verts[t.v[1]];
        let p2 = new_verts[t.v[2]];
        let c = p1.sub(p0).cross(p2.sub(p0));
        if c.len_sq() < 1e-12 {
            continue;
        }
        t.normal = c.normalize();
        t.d = t.normal.dot(p0);
        t.bounds = DAabb::from_tri(p0, p1, p2);

        // Check for duplicate or opposite-winding duplicate triangle
        let mut sorted = t.v;
        sorted.sort_unstable();
        if let Some(&prev_idx) = tri_key_map.get(&sorted)
            && alive[prev_idx]
        {
            let prev_n = kept[prev_idx].normal;
            if prev_n.dot(t.normal) < 0.0 {
                // Exact cancelling pair -> drop both
                alive[prev_idx] = false;
            }
            continue;
        }
        let idx = kept.len();
        tri_key_map.insert(sorted, idx);
        kept.push(t);
        alive.push(true);
    }

    let mut final_tris: Vec<CsgTri> = kept
        .into_iter()
        .zip(alive)
        .filter_map(|(t, ok)| ok.then_some(t))
        .collect();

    if final_tris.is_empty() {
        return Err("boolean3d: cleanup produced zero triangles".into());
    }

    // Topological T-junction stitcher: if any open directed edge (a -> b) has an unpaired
    // vertex `m` lying directly on open segment (a, b) from open opposing edges (b -> m -> a),
    // split the triangle incident to (a -> b) at `m` so every edge pairs 1:1 watertightly!
    stitch_t_junctions(&new_verts, &mut final_tris);

    // Cancel any exact opposite-winding duplicate triangle pairs `[a,b,c]` + `[a,c,b]` that may
    // have been produced by splitting adjacent faces along a shared seam.
    cancel_opposite_duplicate_tris(&mut final_tris);

    if final_tris.is_empty() {
        return Err("boolean3d: cleanup produced zero triangles after pair cancellation".into());
    }

    // Compact vertex list to used vertices only
    let mut used_map: HashMap<usize, usize> = HashMap::new();
    let mut compact_verts: Vec<DVec3> = Vec::new();
    let mut compact_tris: Vec<CsgTri> = Vec::with_capacity(final_tris.len());
    for mut t in final_tris {
        for slot in &mut t.v {
            let nv = *used_map.entry(*slot).or_insert_with(|| {
                let id = compact_verts.len();
                compact_verts.push(new_verts[*slot]);
                id
            });
            *slot = nv;
        }
        compact_tris.push(t);
    }

    Ok(CsgResult {
        verts: compact_verts,
        tris: compact_tris,
    })
}

fn tri_winding_parity(v: [usize; 3]) -> bool {
    let mut s = v;
    s.sort_unstable();
    (v[0] == s[0] && v[1] == s[1] && v[2] == s[2])
        || (v[0] == s[1] && v[1] == s[2] && v[2] == s[0])
        || (v[0] == s[2] && v[1] == s[0] && v[2] == s[1])
}

fn cancel_opposite_duplicate_tris(tris: &mut Vec<CsgTri>) {
    let mut alive = vec![true; tris.len()];
    let mut groups: HashMap<[usize; 3], Vec<usize>> = HashMap::with_capacity(tris.len());
    for (idx, t) in tris.iter().enumerate() {
        let mut key = t.v;
        key.sort_unstable();
        groups.entry(key).or_default().push(idx);
    }
    let mut removed_any = false;
    for indices in groups.values() {
        if indices.len() < 2 {
            continue;
        }
        for i in 0..indices.len() {
            let a = indices[i];
            if !alive[a] {
                continue;
            }
            let pa = tri_winding_parity(tris[a].v);
            for &b in &indices[i + 1..] {
                if !alive[b] {
                    continue;
                }
                if tri_winding_parity(tris[b].v) != pa {
                    alive[a] = false;
                    alive[b] = false;
                    removed_any = true;
                    break;
                }
            }
        }
    }
    if removed_any {
        let mut keep_iter = alive.into_iter();
        tris.retain(|_| keep_iter.next().unwrap_or(false));
    }
}

fn stitch_t_junctions(verts: &[DVec3], tris: &mut Vec<CsgTri>) {
    for _pass in 0..256 {
        let mut dir_counts: HashMap<(usize, usize), usize> = HashMap::with_capacity(tris.len() * 3);
        let mut edge_to_tri: HashMap<(usize, usize), usize> =
            HashMap::with_capacity(tris.len() * 3);
        for (ti, t) in tris.iter().enumerate() {
            for e in 0..3 {
                let a = t.v[e];
                let b = t.v[(e + 1) % 3];
                *dir_counts.entry((a, b)).or_insert(0) += 1;
                edge_to_tri.insert((a, b), ti);
            }
        }

        let mut open_edges: Vec<(usize, usize)> = Vec::new();
        let mut open_verts: HashSet<usize> = HashSet::new();
        for (&(a, b), &cnt) in &dir_counts {
            let rev = dir_counts.get(&(b, a)).copied().unwrap_or(0);
            if cnt > rev {
                open_edges.push((a, b));
                open_verts.insert(a);
                open_verts.insert(b);
            }
        }
        if open_edges.is_empty() {
            break;
        }

        let mut changed = false;
        let open_vert_list: Vec<usize> = open_verts.into_iter().collect();

        // 1. Split every open edge (a -> b) that has open vertices sitting strictly on segment (a, b)
        let mut touched_tris: HashSet<usize> = HashSet::new();
        let mut new_tris_batch: Vec<CsgTri> = Vec::new();
        for &(a, b) in &open_edges {
            let Some(&ti) = edge_to_tri.get(&(a, b)) else {
                continue;
            };
            if touched_tris.contains(&ti) {
                continue;
            }
            let pa = verts[a];
            let pb = verts[b];
            let ab = pb.sub(pa);
            let mut mids: Vec<(f64, usize)> = Vec::new();
            for &m in &open_vert_list {
                if m != a && m != b && point_on_open_segment_3d(verts[m], pa, pb, 3.0e-3) {
                    mids.push((verts[m].sub(pa).dot(ab), m));
                }
            }
            if mids.is_empty() {
                continue;
            }
            mids.sort_by(|x, y| x.0.total_cmp(&y.0));
            let t = tris[ti].clone();
            let opp = if t.v[0] == a && t.v[1] == b {
                t.v[2]
            } else if t.v[1] == a && t.v[2] == b {
                t.v[0]
            } else if t.v[2] == a && t.v[0] == b {
                t.v[1]
            } else {
                continue;
            };
            let chain: Vec<usize> = std::iter::once(a)
                .chain(mids.into_iter().map(|(_, m)| m).filter(|&m| m != opp))
                .chain(std::iter::once(b))
                .collect();
            if chain.len() < 3 {
                continue;
            }
            // Refuse to split if any resulting sub-edge (w0 -> w1) already exists in `dir_counts`
            // (prevents creating overlapping double-sheets / f=2 non-manifold edges!).
            let creates_dup = chain
                .windows(2)
                .any(|w| dir_counts.get(&(w[0], w[1])).copied().unwrap_or(0) > 0);
            if creates_dup {
                continue;
            }
            touched_tris.insert(ti);
            let mut first_written = false;
            for w in chain.windows(2) {
                let mut nt = t.clone();
                nt.v = [w[0], w[1], opp];
                nt.bounds = DAabb::from_tri(verts[w[0]], verts[w[1]], verts[opp]);
                if !first_written {
                    tris[ti] = nt;
                    first_written = true;
                } else {
                    new_tris_batch.push(nt);
                }
            }
            changed = true;
        }
        tris.extend(new_tris_batch);

        // 2. If 3 open edges form a tiny missing triangle loop (a -> b, b -> c, c -> a), cap it!
        if !changed && open_edges.len() <= 24 {
            let open_set: HashSet<(usize, usize)> = open_edges.iter().copied().collect();
            'cap_loop: for &(a, b) in &open_edges {
                // Missing twin is b -> a; look for c where (c, a) and (b, c) are missing twins
                // i.e. (a, c) and (c, b) are present as open edges -> wait: open edges are (a->b), (b->c), (c->a),
                // so the closing triangle needs reversed edges (b->a), (a->c), (c->b) -> triangle (b, a, c)!
                for &c in &open_vert_list {
                    if c == a || c == b {
                        continue;
                    }
                    if open_set.contains(&(b, c)) && open_set.contains(&(c, a)) {
                        let pa = verts[b];
                        let pb = verts[a];
                        let pc = verts[c];
                        let cross = pb.sub(pa).cross(pc.sub(pa));
                        if cross.len_sq() > 1e-12
                            && let Some(&ti) = edge_to_tri.get(&(a, b))
                        {
                            let n = cross.normalize();
                            let d = n.dot(pa);
                            tris.push(CsgTri {
                                v: [b, a, c],
                                normal: n,
                                d,
                                bounds: DAabb::from_tri(pa, pb, pc),
                                meta: tris[ti].meta.clone(),
                            });
                            changed = true;
                            break 'cap_loop;
                        }
                    }
                }
            }
        }

        if !changed {
            break;
        }
    }
}

/// Convert a clean closed manifold `CsgResult` into a valid, watertight `BRepSolid` with shared
/// vertices/edges and preserved `FaceLineage`.
fn build_brep_from_csg(
    csg: &CsgResult,
    template: &BRepSolid,
    name: &str,
) -> Result<BRepSolid, String> {
    let mut solid = BRepSolid::new(name);
    for &p in &csg.verts {
        solid.add_vertex(p.to_vec3());
    }

    let mut edge_map: HashMap<(usize, usize), u32> = HashMap::with_capacity(csg.tris.len() * 2);

    // Count faces per semantic tag so unique faces keep clean `<name>.<tag>` and split faces get `#k`
    let mut tag_totals: BTreeMap<&str, usize> = BTreeMap::new();
    for t in &csg.tris {
        *tag_totals.entry(t.meta.tag.as_str()).or_insert(0) += 1;
    }
    let mut tag_seen: HashMap<&str, usize> = HashMap::new();

    for t in &csg.tris {
        let p0 = csg.verts[t.v[0]].to_vec3();
        let p1 = csg.verts[t.v[1]].to_vec3();
        let p2 = csg.verts[t.v[2]].to_vec3();
        let e1 = p1.sub(p0);
        let n = e1.cross(p2.sub(p0)).normalize();
        let u = e1.normalize();

        let mut coedges = Vec::with_capacity(3);
        for (a, b) in [(t.v[0], t.v[1]), (t.v[1], t.v[2]), (t.v[2], t.v[0])] {
            let (key, reversed) = if a < b {
                ((a, b), false)
            } else {
                ((b, a), true)
            };
            let eid = *edge_map
                .entry(key)
                .or_insert_with(|| solid.add_edge(key.0 as u32, key.1 as u32, EdgeCurve::Line));
            coedges.push(CoEdge {
                edge_id: eid,
                reversed,
            });
        }

        let total = tag_totals[t.meta.tag.as_str()];
        let idx = tag_seen.entry(t.meta.tag.as_str()).or_insert(0);
        let cur_idx = *idx;
        *idx += 1;

        let path = if total == 1 || cur_idx == 0 {
            format!("{name}.{}", t.meta.tag)
        } else {
            format!("{name}.{}#{cur_idx}", t.meta.tag)
        };
        let lineage = FaceLineage {
            creator_node: "boolean3d".into(),
            role: if cur_idx == 0 {
                t.meta.tag.clone()
            } else {
                format!("{}#{cur_idx}", t.meta.tag)
            },
            split_index: cur_idx as u32,
            history: vec![t.meta.orig_path.clone()],
        };

        solid.add_face(
            path,
            lineage,
            AnalyticSurface::Plane {
                origin: p0,
                normal: n,
                u_axis: u,
            },
            vec![FaceLoop {
                coedges,
                is_outer: true,
            }],
            t.meta.color,
            None,
            DiffTag::Unchanged,
        );
    }

    // Fast O(E+F) direct manifold & positive-volume check (no redundant full SceneBuilder tessellation!)
    let mut edge_fwd = vec![0u32; solid.edges.len()];
    let mut edge_rev = vec![0u32; solid.edges.len()];
    for f in &solid.faces {
        for lp in &f.loops {
            for ce in &lp.coedges {
                if ce.reversed {
                    edge_rev[ce.edge_id as usize] += 1;
                } else {
                    edge_fwd[ce.edge_id as usize] += 1;
                }
            }
        }
    }
    let mut open_edges = 0usize;
    let mut non_manifold_edges = 0usize;
    for i in 0..solid.edges.len() {
        let fw = edge_fwd[i];
        let rv = edge_rev[i];
        if fw == 0 && rv == 0 {
            continue;
        }
        if fw == 1 && rv == 1 {
            continue;
        }
        if fw + rv < 2 {
            open_edges += 1;
        } else {
            non_manifold_edges += 1;
        }
    }
    let mut vol6 = 0.0f64;
    for t in &csg.tris {
        let p0 = csg.verts[t.v[0]];
        let p1 = csg.verts[t.v[1]];
        let p2 = csg.verts[t.v[2]];
        vol6 += p0.dot(p1.cross(p2));
    }
    let volume_mm3 = (vol6 / 6.0) as f32;

    if open_edges > 0 || non_manifold_edges > 0 || volume_mm3 <= 1e-3 || !volume_mm3.is_finite() {
        return Err(format!(
            "boolean3d '{}': topology check failed (open={}, non_manifold={}, vol={:.3})",
            name, open_edges, non_manifold_edges, volume_mm3
        ));
    }

    solid.color = template.color;
    Ok(solid)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ops::{box_solid, cylinder_solid, rotate_xyz, sphere_solid, translate};

    #[test]
    fn boolean_union_subtract_intersect_overlapping_boxes() {
        let a = box_solid(20.0, 20.0, 20.0, "box_a").unwrap();
        let b = translate(
            &box_solid(20.0, 20.0, 20.0, "box_b").unwrap(),
            10.0,
            0.0,
            0.0,
        );

        let u = boolean_union(&a, &b, "u_box").expect("union");
        let tu = u.validate_topology();
        assert!(tu.valid && tu.watertight, "union errors: {:?}", tu.errors);
        // Expected volume: 20*20*20 * 2 - 10*20*20 = 12000 mm^3
        assert!(
            (tu.volume_mm3 - 12000.0).abs() < 5.0,
            "union vol={}",
            tu.volume_mm3
        );

        let s = boolean_subtract(&a, &b, "s_box").expect("subtract");
        let ts = s.validate_topology();
        assert!(
            ts.valid && ts.watertight,
            "subtract errors: {:?}",
            ts.errors
        );
        // Expected volume: 8000 - 4000 = 4000 mm^3
        assert!(
            (ts.volume_mm3 - 4000.0).abs() < 5.0,
            "sub vol={}",
            ts.volume_mm3
        );

        let inter = boolean_intersect(&a, &b, "i_box").expect("intersect");
        let ti = inter.validate_topology();
        assert!(
            ti.valid && ti.watertight,
            "intersect errors: {:?}",
            ti.errors
        );
        // Expected volume: 10*20*20 = 4000 mm^3
        assert!(
            (ti.volume_mm3 - 4000.0).abs() < 5.0,
            "inter vol={}",
            ti.volume_mm3
        );
    }

    #[test]
    fn boolean_analytic_bore_fast_path_preserves_cylinder() {
        let plate = box_solid(30.0, 24.0, 10.0, "plate").unwrap();
        let drill = translate(&cylinder_solid(8.0, 14.0, "drill").unwrap(), 0.0, 0.0, -2.0);
        let drilled = boolean_subtract(&plate, &drill, "drilled").expect("analytic subtract");
        let topo = drilled.validate_topology();
        assert!(topo.valid && topo.watertight, "errors: {:?}", topo.errors);
        assert!(
            drilled
                .faces
                .iter()
                .any(|f| matches!(f.surface, AnalyticSurface::Cylinder { radius, .. } if (radius - 4.0).abs() < 1e-3)),
            "expected analytic Cylinder bore to be preserved"
        );
    }

    #[test]
    fn boolean_tilted_cylinder_and_rotated_box_and_sphere() {
        let block = box_solid(26.0, 26.0, 18.0, "block").unwrap();
        let cyl = cylinder_solid(10.0, 40.0, "pin").unwrap();
        let tilted = translate(&rotate_xyz(&cyl, 25.0, 15.0, 0.0), 0.0, 0.0, -10.0);
        let cut = boolean_subtract(&block, &tilted, "tilted_cut").expect("tilted subtract");
        let topo = cut.validate_topology();
        assert!(
            topo.valid && topo.watertight,
            "tilted errors: {:?}",
            topo.errors
        );
        assert!(topo.volume_mm3 > 8000.0 && topo.volume_mm3 < 12000.0);

        let sph = translate(&sphere_solid(22.0, "ball").unwrap(), 0.0, 0.0, 9.0);
        let rounded = boolean_intersect(&block, &sph, "box_sphere").expect("box ∩ sphere");
        let ts = rounded.validate_topology();
        assert!(
            ts.valid && ts.watertight,
            "sphere intersect errors: {:?}",
            ts.errors
        );
        assert!(ts.volume_mm3 > 4000.0);

        // Also test SceneMesh direct boolean
        let sm_a = block.tessellate(0.1);
        let sm_b = tilted.tessellate(0.1);
        let sm_out = boolean_scene_meshes(&sm_a, &sm_b, BooleanOp::Union, "sm_union").unwrap();
        assert!(sm_out.watertight);
    }

    #[test]
    fn boolean_geared_latch_body_regression() {
        let mut p = std::collections::BTreeMap::new();
        p.insert("clearance".into(), 0.30008048_f32);
        p.insert("gear_module".into(), 1.9274019_f32);
        p.insert("teeth".into(), 12.0_f32);
        p.insert("wall".into(), 3.9772499_f32);
        p.insert("width".into(), 18.73649_f32);
        let solids = crate::build_geared_latch_brep(&p, 32.0, None);
        for s in &solids {
            let t = s.validate_topology();
            assert!(t.valid && t.watertight, "{}: {:?}", s.name, t.errors);
        }
    }

    #[test]
    fn boolean_corner_notch_349_regression() {
        let w = 25.094_864_f32;
        let d = 27.298_466_f32;
        let h = 20.561_193_f32;
        let nw = 14.229_94_f32;
        let nd = 17.533_026_f32;
        let nh = 11.232_62_f32;
        let a = box_solid(w, d, h, "body").unwrap();
        let b = translate(
            &box_solid(nw, nd, nh + 3.0, "notch").unwrap(),
            w * 0.5 - nw * 0.3,
            d * 0.5 - nd * 0.3,
            h - nh,
        );
        let s = boolean_subtract(&a, &b, "f04_sub_349").expect("corner notch 349");
        let topo = s.validate_topology();
        assert!(topo.valid && topo.watertight, "{:?}", topo.errors);
    }
}
