use crate::builder::SceneBuilder;
use crate::profile2d::{Vec2, triangulate_polygon_with_holes};
use crate::{Aabb, DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::fmt;

/// Exact analytic 3D surface representation for B-rep faces (maps 1:1 to ISO-10303-21 AP214).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum AnalyticSurface {
    Plane {
        origin: Vec3,
        normal: Vec3,
        u_axis: Vec3,
    },
    Cylinder {
        origin: Vec3,
        axis: Vec3,
        radius: f32,
        inward: bool,
    },
    Cone {
        origin: Vec3,
        axis: Vec3,
        r_bottom: f32,
        r_top: f32,
        height: f32,
        inward: bool,
    },
    Sphere {
        center: Vec3,
        radius: f32,
    },
    Torus {
        center: Vec3,
        axis: Vec3,
        major_r: f32,
        minor_r: f32,
    },
}

impl AnalyticSurface {
    pub fn to_surface_kind(&self) -> SurfaceKind {
        match *self {
            Self::Plane { .. } => SurfaceKind::Plane,
            Self::Cylinder { radius, axis, .. } => SurfaceKind::Cylinder {
                radius,
                axis: axis.normalize(),
            },
            Self::Cone { .. } => SurfaceKind::Cone,
            Self::Sphere { radius, .. } => SurfaceKind::Sphere { radius },
            Self::Torus {
                axis,
                major_r,
                minor_r,
                ..
            } => SurfaceKind::Torus {
                major_radius: major_r,
                minor_radius: minor_r,
                axis: axis.normalize(),
            },
        }
    }
}

/// Exact 3D edge curve representation (maps 1:1 to STEP `LINE` and `CIRCLE`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum EdgeCurve {
    Line,
    Circle {
        center: Vec3,
        axis: Vec3,
        /// Unit vector from `center` toward the `start` vertex of this edge.
        u_axis: Vec3,
        radius: f32,
        /// True for a closed 360-degree circle (`start == end`).
        full_circle: bool,
        /// Positive CCW angular sweep around `axis` in radians (`TAU` for full circle).
        sweep_rad: f32,
    },
}

/// Persistent topological lineage for a B-rep face across parametric rebuilds & splits.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FaceLineage {
    pub creator_node: String,
    pub role: String,
    pub split_index: u32,
    pub history: Vec<String>,
}

impl FaceLineage {
    pub fn new(creator_node: impl Into<String>, role: impl Into<String>) -> Self {
        Self {
            creator_node: creator_node.into(),
            role: role.into(),
            split_index: 0,
            history: Vec::new(),
        }
    }
}

/// Persistent topological face resolution errors (`#REF!`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum RefError {
    NotFound {
        selector: String,
        available: Vec<String>,
    },
    Ambiguous {
        selector: String,
        candidates: Vec<String>,
    },
}

impl fmt::Display for RefError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotFound {
                selector,
                available,
            } => {
                let preview: Vec<&str> = available.iter().take(8).map(|s| s.as_str()).collect();
                let suffix = if available.len() > 8 { ", ..." } else { "" };
                write!(
                    f,
                    "#REF! Face selector '{selector}' did not match any face. Available faces: [{}{suffix}].",
                    preview.join(", ")
                )
            }
            Self::Ambiguous {
                selector,
                candidates,
            } => {
                let example = candidates.first().map(|s| s.as_str()).unwrap_or(selector);
                write!(
                    f,
                    "#REF! Face selector '{selector}' is ambiguous (matched {} faces: [{}]). A parametric split or shared role requires an explicit path such as '{example}'.",
                    candidates.len(),
                    candidates.join(", ")
                )
            }
        }
    }
}

impl std::error::Error for RefError {}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BRepVertex {
    pub id: u32,
    pub pos: Vec3,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BRepEdge {
    pub id: u32,
    pub start: u32,
    pub end: u32,
    pub curve: EdgeCurve,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CoEdge {
    pub edge_id: u32,
    pub reversed: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FaceLoop {
    pub coedges: Vec<CoEdge>,
    pub is_outer: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BRepFace {
    pub id: u32,
    pub path: String,
    pub lineage: FaceLineage,
    pub surface: AnalyticSurface,
    pub loops: Vec<FaceLoop>,
    pub color: [f32; 3],
    pub min_wall_mm: Option<f32>,
    pub diff: DiffTag,
}

/// Semantic Product & Manufacturing Information (PMI) annotation category for STEP AP242.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PmiKind {
    DimensionalSize,
    Iso286Fit,
    Flatness,
    Perpendicularity,
    Position,
    Datum,
    SurfaceFinish,
    MustRule,
}

impl PmiKind {
    pub fn as_tag(self) -> &'static str {
        match self {
            Self::DimensionalSize => "DIMENSIONAL_SIZE",
            Self::Iso286Fit => "ISO286_FIT",
            Self::Flatness => "FLATNESS",
            Self::Perpendicularity => "PERPENDICULARITY",
            Self::Position => "POSITION",
            Self::Datum => "DATUM",
            Self::SurfaceFinish => "SURFACE_FINISH",
            Self::MustRule => "MUST_RULE",
        }
    }

    pub fn from_tag(tag: &str) -> Option<Self> {
        match tag.trim().to_ascii_uppercase().as_str() {
            "DIMENSIONAL_SIZE" => Some(Self::DimensionalSize),
            "ISO286_FIT" => Some(Self::Iso286Fit),
            "FLATNESS" => Some(Self::Flatness),
            "PERPENDICULARITY" => Some(Self::Perpendicularity),
            "POSITION" => Some(Self::Position),
            "DATUM" => Some(Self::Datum),
            "SURFACE_FINISH" => Some(Self::SurfaceFinish),
            "MUST_RULE" => Some(Self::MustRule),
            _ => None,
        }
    }
}

/// Semantic PMI annotation bound to a named topological face or datum for STEP AP242 exchange.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepPmiAnnotation {
    pub id: String,
    pub kind: PmiKind,
    pub target_face: String,
    pub label: String,
    pub nominal_mm: Option<f64>,
    pub lower_tol_mm: Option<f64>,
    pub upper_tol_mm: Option<f64>,
    pub datum_ref: Option<String>,
}

/// Complete closed manifold B-rep solid with exact analytic surfaces, persistent face naming,
/// and semantic AP242 PMI / engineering metadata.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BRepSolid {
    pub name: String,
    pub label: String,
    pub material: String,
    pub kind: PartKind,
    pub color: [f32; 3],
    pub explode_dir: Vec3,
    pub density_g_cm3: f32,
    pub vertices: Vec<BRepVertex>,
    pub edges: Vec<BRepEdge>,
    pub faces: Vec<BRepFace>,
    #[serde(default)]
    pub pmi: Vec<StepPmiAnnotation>,
    #[serde(default)]
    pub metadata: BTreeMap<String, String>,
}

/// Topology validation report returned by [`BRepSolid::validate_topology`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TopologyReport {
    pub valid: bool,
    pub watertight: bool,
    pub vertex_count: usize,
    pub edge_count: usize,
    pub face_count: usize,
    pub euler_characteristic: i32,
    pub open_edges: usize,
    pub non_manifold_edges: usize,
    pub volume_mm3: f32,
    pub errors: Vec<String>,
}

/// Multi-solid B-rep assembly helper.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BRepAssembly {
    pub name: String,
    pub solids: Vec<BRepSolid>,
}

impl BRepAssembly {
    pub fn new(name: impl Into<String>, solids: Vec<BRepSolid>) -> Self {
        Self {
            name: name.into(),
            solids,
        }
    }

    pub fn to_scene_mesh(name: &str, solids: &[BRepSolid], chord_tol_mm: f32) -> SceneMesh {
        let mut scene = SceneBuilder::new(name);
        for solid in solids {
            solid.tessellate_into_scene(&mut scene, chord_tol_mm);
        }
        scene.finish()
    }

    pub fn tessellate(&self, chord_tol_mm: f32) -> SceneMesh {
        Self::to_scene_mesh(&self.name, &self.solids, chord_tol_mm)
    }
}

impl BRepSolid {
    pub fn new(name: impl Into<String>) -> Self {
        let name = name.into();
        Self {
            label: name.clone(),
            name,
            material: "PETG".into(),
            kind: PartKind::Printed,
            color: [0.85, 0.48, 0.24],
            explode_dir: Vec3::ZERO,
            density_g_cm3: 1.27,
            vertices: Vec::new(),
            edges: Vec::new(),
            faces: Vec::new(),
            pmi: Vec::new(),
            metadata: BTreeMap::new(),
        }
    }

    pub fn add_pmi(&mut self, ann: StepPmiAnnotation) {
        self.pmi.push(ann);
    }

    pub fn with_pmi(mut self, pmi: Vec<StepPmiAnnotation>) -> Self {
        self.pmi = pmi;
        self
    }

    pub fn with_metadata(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        self.metadata.insert(key.into(), value.into());
        self
    }

    pub fn with_meta(
        mut self,
        label: impl Into<String>,
        material: impl Into<String>,
        kind: PartKind,
        color: [f32; 3],
        explode_dir: Vec3,
        density_g_cm3: f32,
    ) -> Self {
        self.label = label.into();
        self.material = material.into();
        self.kind = kind;
        self.color = color;
        self.explode_dir = explode_dir;
        self.density_g_cm3 = density_g_cm3;
        for f in &mut self.faces {
            f.color = color;
        }
        self
    }

    pub fn add_vertex(&mut self, pos: Vec3) -> u32 {
        let id = self.vertices.len() as u32;
        self.vertices.push(BRepVertex { id, pos });
        id
    }

    pub fn add_edge(&mut self, start: u32, end: u32, curve: EdgeCurve) -> u32 {
        let id = self.edges.len() as u32;
        self.edges.push(BRepEdge {
            id,
            start,
            end,
            curve,
        });
        id
    }

    #[allow(clippy::too_many_arguments)]
    pub fn add_face(
        &mut self,
        path: impl Into<String>,
        lineage: FaceLineage,
        surface: AnalyticSurface,
        loops: Vec<FaceLoop>,
        color: [f32; 3],
        min_wall_mm: Option<f32>,
        diff: DiffTag,
    ) -> u32 {
        let id = self.faces.len() as u32;
        self.faces.push(BRepFace {
            id,
            path: path.into(),
            lineage,
            surface,
            loops,
            color,
            min_wall_mm,
            diff,
        });
        id
    }

    pub fn face_by_id(&self, id: u32) -> Option<&BRepFace> {
        self.faces.iter().find(|f| f.id == id)
    }

    pub fn face_by_id_mut(&mut self, id: u32) -> Option<&mut BRepFace> {
        self.faces.iter_mut().find(|f| f.id == id)
    }

    /// Persistent topological face naming resolver.
    ///
    /// Resolution order:
    /// 1. Exact `face.path` match.
    /// 2. Split-descendant match (`{selector}#*` or `lineage.history` contains `selector`) — returns
    ///    `Err(RefError::Ambiguous)` whenever a face was split into multiple children!
    /// 3. Suffix role match (`face.lineage.role == selector` or `face.path` ends with `.{selector}`
    ///    or `.{selector}#*`) — returns `Err(RefError::Ambiguous)` if multiple faces match!
    /// 4. Otherwise returns `Err(RefError::NotFound)` with available paths.
    pub fn resolve_face(&self, selector: &str) -> Result<u32, RefError> {
        let sel = selector.trim();
        let exact: Vec<&BRepFace> = self.faces.iter().filter(|f| f.path == sel).collect();
        if exact.len() == 1 {
            return Ok(exact[0].id);
        }
        if exact.len() > 1 {
            return Err(RefError::Ambiguous {
                selector: sel.to_string(),
                candidates: exact.iter().map(|f| f.path.clone()).collect(),
            });
        }

        // Check explicit split descendants (e.g. "plate.top" -> "plate.top#0", "plate.top#1")
        let split_prefix = format!("{sel}#");
        let split_hits: Vec<&BRepFace> = self
            .faces
            .iter()
            .filter(|f| {
                f.path.starts_with(&split_prefix) || f.lineage.history.iter().any(|h| h == sel)
            })
            .collect();
        if split_hits.len() == 1 {
            return Ok(split_hits[0].id);
        }
        if split_hits.len() > 1 {
            return Err(RefError::Ambiguous {
                selector: sel.to_string(),
                candidates: split_hits.iter().map(|f| f.path.clone()).collect(),
            });
        }

        // Suffix / role match (e.g. "seat" matching "housing.seat", or "top" matching "plate.top#0" & "plate.top#1")
        let dot_suffix = format!(".{sel}");
        let dot_split = format!(".{sel}#");
        let suffix_hits: Vec<&BRepFace> = self
            .faces
            .iter()
            .filter(|f| {
                f.lineage.role == sel
                    || f.path.ends_with(&dot_suffix)
                    || f.path.contains(&dot_split)
                    || f.lineage
                        .history
                        .iter()
                        .any(|h| h == sel || h.ends_with(&dot_suffix))
            })
            .collect();
        if suffix_hits.len() == 1 {
            return Ok(suffix_hits[0].id);
        }
        if suffix_hits.len() > 1 {
            return Err(RefError::Ambiguous {
                selector: sel.to_string(),
                candidates: suffix_hits.iter().map(|f| f.path.clone()).collect(),
            });
        }

        Err(RefError::NotFound {
            selector: sel.to_string(),
            available: self.faces.iter().map(|f| f.path.clone()).collect(),
        })
    }

    /// Compute exact bounding box over vertices and analytic curved surfaces.
    pub fn bounds(&self) -> Aabb {
        let mut aabb = Aabb::EMPTY;
        for v in &self.vertices {
            aabb.include_point(v.pos);
        }
        for e in &self.edges {
            if let EdgeCurve::Circle {
                center,
                axis,
                u_axis,
                radius,
                full_circle,
                sweep_rad,
            } = e.curve
            {
                let v_axis = axis.normalize().cross(u_axis.normalize()).normalize();
                if full_circle {
                    // Exact circle extrema along each world axis
                    let ext = Vec3::new(
                        radius * (u_axis.x * u_axis.x + v_axis.x * v_axis.x).sqrt(),
                        radius * (u_axis.y * u_axis.y + v_axis.y * v_axis.y).sqrt(),
                        radius * (u_axis.z * u_axis.z + v_axis.z * v_axis.z).sqrt(),
                    );
                    aabb.include_point(center.sub(ext));
                    aabb.include_point(center.add(ext));
                } else {
                    // Exact closed-form extrema of 3D circular arc along X, Y, Z + endpoints!
                    let u = u_axis.normalize();
                    let eval = |a: f32| {
                        center
                            .add(u.scale(radius * a.cos()))
                            .add(v_axis.scale(radius * a.sin()))
                    };
                    aabb.include_point(eval(0.0));
                    aabb.include_point(eval(sweep_rad));
                    for (uk, vk) in [(u.x, v_axis.x), (u.y, v_axis.y), (u.z, v_axis.z)] {
                        if uk.hypot(vk) < 1e-6 {
                            continue;
                        }
                        let base = vk.atan2(uk);
                        for cand in [base, base + PI] {
                            let mut t = cand.rem_euclid(TAU);
                            if t > TAU - 1e-6 {
                                t = 0.0;
                            }
                            if t <= sweep_rad + 1e-5 {
                                aabb.include_point(eval(t.min(sweep_rad)));
                            }
                        }
                    }
                }
            }
        }
        for f in &self.faces {
            match f.surface {
                AnalyticSurface::Cone {
                    origin,
                    axis,
                    r_bottom,
                    r_top,
                    height,
                    ..
                } => {
                    if r_top <= 1e-5 {
                        aabb.include_point(origin.add(axis.normalize().scale(height)));
                    }
                    if r_bottom <= 1e-5 {
                        aabb.include_point(origin);
                    }
                }
                AnalyticSurface::Sphere { center, radius } => {
                    let r = Vec3::new(radius, radius, radius);
                    aabb.include_point(center.sub(r));
                    aabb.include_point(center.add(r));
                }
                AnalyticSurface::Torus {
                    center,
                    axis,
                    major_r,
                    minor_r,
                } => {
                    let ax = axis.normalize();
                    let (u, v) = ortho_basis(ax);
                    let r_max = major_r + minor_r;
                    let ex = (r_max * (u.x * u.x + v.x * v.x).sqrt()) + minor_r * ax.x.abs();
                    let ey = (r_max * (u.y * u.y + v.y * v.y).sqrt()) + minor_r * ax.y.abs();
                    let ez = (r_max * (u.z * u.z + v.z * v.z).sqrt()) + minor_r * ax.z.abs();
                    let ext = Vec3::new(ex, ey, ez);
                    aabb.include_point(center.sub(ext));
                    aabb.include_point(center.add(ext));
                }
                _ => {}
            }
        }
        aabb
    }

    /// Validate B-rep topological & geometric invariants + watertightness check.
    pub fn validate_topology(&self) -> TopologyReport {
        let mut errors = Vec::new();
        if self.vertices.is_empty() {
            errors.push("solid has zero vertices".into());
        }
        if self.edges.is_empty() {
            errors.push("solid has zero edges".into());
        }
        if self.faces.is_empty() {
            errors.push("solid has zero faces".into());
        }

        // Verify edge vertex indices and curve invariants
        for e in &self.edges {
            if (e.start as usize) >= self.vertices.len() || (e.end as usize) >= self.vertices.len()
            {
                errors.push(format!("edge {} references out-of-range vertex", e.id));
            }
            if let EdgeCurve::Circle {
                radius, sweep_rad, ..
            } = e.curve
            {
                if radius <= 0.0 || !radius.is_finite() {
                    errors.push(format!("edge {} has invalid circle radius {radius}", e.id));
                }
                if sweep_rad <= 0.0 || !sweep_rad.is_finite() {
                    errors.push(format!("edge {} has invalid sweep {sweep_rad}", e.id));
                }
            }
        }

        // Verify faces, loops, analytic radii, and edge manifold pairing using flat O(1) arrays
        let mut edge_fwd = vec![0usize; self.edges.len()];
        let mut edge_rev = vec![0usize; self.edges.len()];

        for face in &self.faces {
            if face.loops.is_empty() {
                errors.push(format!("face '{}' has zero loops", face.path));
            }
            match face.surface {
                AnalyticSurface::Cylinder { radius, .. }
                    if radius <= 0.0 || !radius.is_finite() =>
                {
                    errors.push(format!("face '{}' has invalid cylinder radius", face.path));
                }
                AnalyticSurface::Cone {
                    r_bottom,
                    r_top,
                    height,
                    ..
                } if r_bottom < 0.0
                    || r_top < 0.0
                    || (r_bottom <= 0.0 && r_top <= 0.0)
                    || height <= 0.0 =>
                {
                    errors.push(format!("face '{}' has invalid cone dimensions", face.path));
                }
                AnalyticSurface::Sphere { radius, .. } if radius <= 0.0 || !radius.is_finite() => {
                    errors.push(format!("face '{}' has invalid sphere radius", face.path));
                }
                AnalyticSurface::Torus {
                    major_r, minor_r, ..
                } if minor_r <= 0.0 || major_r <= minor_r => {
                    errors.push(format!("face '{}' has invalid torus radii", face.path));
                }
                _ => {}
            }

            for lp in &face.loops {
                if lp.coedges.is_empty() {
                    errors.push(format!("face '{}' has empty loop", face.path));
                    continue;
                }
                let m = lp.coedges.len();
                for i in 0..m {
                    let ce = lp.coedges[i];
                    let eid = ce.edge_id as usize;
                    let Some(edge) = self.edges.get(eid) else {
                        errors.push(format!(
                            "face '{}' references missing edge {}",
                            face.path, ce.edge_id
                        ));
                        continue;
                    };
                    if ce.reversed {
                        edge_rev[eid] += 1;
                    } else {
                        edge_fwd[eid] += 1;
                    }

                    // Verify closed loop connectivity
                    let next_ce = lp.coedges[(i + 1) % m];
                    if let Some(next_edge) = self.edges.get(next_ce.edge_id as usize) {
                        let cur_end = if ce.reversed { edge.start } else { edge.end };
                        let nxt_start = if next_ce.reversed {
                            next_edge.end
                        } else {
                            next_edge.start
                        };
                        if cur_end != nxt_start {
                            errors.push(format!(
                                "face '{}' loop disconnected between edge {} (v{}) and edge {} (v{})",
                                face.path, ce.edge_id, cur_end, next_ce.edge_id, nxt_start
                            ));
                        }
                    }
                }
            }
        }

        let mut open_edges = 0usize;
        let mut non_manifold_edges = 0usize;
        let mut e_used = 0i32;
        for (eid, e) in self.edges.iter().enumerate() {
            let f = edge_fwd[eid];
            let r = edge_rev[eid];
            if f == 0 && r == 0 {
                continue; // unused helper edge
            }
            e_used += 1;
            if f == 1 && r == 1 {
                continue; // ideal 2-manifold paired edge
            }
            if f + r < 2 {
                open_edges += 1;
                errors.push(format!("edge {} is open (fwd={f}, rev={r})", e.id));
            } else {
                non_manifold_edges += 1;
                errors.push(format!(
                    "edge {} is non-manifold or misoriented (fwd={f}, rev={r})",
                    e.id
                ));
            }
        }

        let mesh = self.tessellate(0.05);
        let watertight = mesh.watertight;
        let volume_mm3 = mesh.parts.first().map(|p| p.volume_mm3).unwrap_or(0.0);
        if !watertight {
            errors.push("tessellated shell failed watertight manifold verification".into());
        }
        if volume_mm3 <= 1e-3 || !volume_mm3.is_finite() {
            errors.push(format!("solid has non-positive volume ({volume_mm3})"));
        }
        if mesh.vertices.is_empty()
            || mesh
                .vertices
                .iter()
                .any(|v| v.normal.iter().any(|c| !c.is_finite()))
        {
            errors.push("tessellated shell contains non-finite vertex normal".into());
        }

        let v = self.vertices.len() as i32;
        let f = self.faces.len() as i32;

        TopologyReport {
            valid: errors.is_empty(),
            watertight,
            vertex_count: self.vertices.len(),
            edge_count: e_used as usize,
            face_count: self.faces.len(),
            euler_characteristic: v - e_used + f,
            open_edges,
            non_manifold_edges,
            volume_mm3,
            errors,
        }
    }

    /// Adaptive watertight tessellation into a standalone `SceneMesh`.
    pub fn tessellate(&self, chord_tol_mm: f32) -> SceneMesh {
        let mut scene = SceneBuilder::new(self.name.clone());
        self.tessellate_into_scene(&mut scene, chord_tol_mm);
        scene.finish()
    }

    /// Tessellate this B-rep solid into an existing `SceneBuilder` with exact analytical normals
    /// and deterministic shared edge discretization for guaranteed watertight stitching.
    pub(crate) fn tessellate_into_scene(&self, scene: &mut SceneBuilder, chord_tol_mm: f32) {
        let mut pb = scene.start_part(
            self.name.clone(),
            self.label.clone(),
            self.material.clone(),
            self.kind.clone(),
            self.color,
            self.explode_dir,
            self.density_g_cm3,
        );

        // 1. Precompute unified per-edge segment counts so paired curved boundaries
        //    (e.g. conical frustum rings, torus equators, cylinder ends) always match 1:1.
        let mut edge_segs: Vec<usize> = self
            .edges
            .iter()
            .map(|e| match e.curve {
                EdgeCurve::Line => 1,
                EdgeCurve::Circle {
                    radius, sweep_rad, ..
                } => adaptive_circle_segments(radius, sweep_rad, chord_tol_mm),
            })
            .collect();

        // Synchronize circle edge segment counts across paired loops of Cylinder/Cone/Torus faces
        // to fixed point so chained revolved fillets/cones always match 1:1 along shared rings!
        for _ in 0..32 {
            let mut changed = false;
            for face in &self.faces {
                match face.surface {
                    AnalyticSurface::Cylinder { .. }
                    | AnalyticSurface::Cone { .. }
                    | AnalyticSurface::Torus { .. } => {
                        let circle_edges: Vec<usize> = face
                            .loops
                            .iter()
                            .flat_map(|lp| lp.coedges.iter())
                            .filter_map(|ce| {
                                let eid = ce.edge_id as usize;
                                matches!(
                                    self.edges.get(eid).map(|e| &e.curve),
                                    Some(EdgeCurve::Circle { .. })
                                )
                                .then_some(eid)
                            })
                            .collect();
                        if circle_edges.len() >= 2 {
                            let max_s = circle_edges
                                .iter()
                                .map(|&eid| edge_segs[eid])
                                .max()
                                .unwrap_or(16);
                            for eid in circle_edges {
                                if edge_segs[eid] != max_s {
                                    edge_segs[eid] = max_s;
                                    changed = true;
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
            if !changed {
                break;
            }
        }

        // 2. Tessellate each B-rep face using exact analytic surface rules & canonical edges
        for face in &self.faces {
            let fid = pb.add_face(
                face.path.clone(),
                face.surface.to_surface_kind(),
                face.color,
                face.min_wall_mm,
                face.diff,
            );

            match face.surface {
                AnalyticSurface::Plane {
                    origin,
                    normal,
                    u_axis,
                } => {
                    self.tessellate_plane_face(
                        &mut pb, fid, face, origin, normal, u_axis, &edge_segs,
                    );
                }
                AnalyticSurface::Cylinder {
                    origin,
                    axis,
                    radius,
                    inward,
                } => {
                    self.tessellate_cylinder_face(
                        &mut pb, fid, face, origin, axis, radius, inward, &edge_segs,
                    );
                }
                AnalyticSurface::Cone {
                    origin,
                    axis,
                    r_bottom,
                    r_top,
                    height,
                    inward,
                } => {
                    self.tessellate_cone_face(
                        &mut pb, fid, face, origin, axis, r_bottom, r_top, height, inward,
                        &edge_segs,
                    );
                }
                AnalyticSurface::Sphere { center, radius } => {
                    self.tessellate_sphere_face(&mut pb, fid, face, center, radius, &edge_segs);
                }
                AnalyticSurface::Torus {
                    center,
                    axis,
                    major_r,
                    minor_r,
                } => {
                    self.tessellate_torus_face(
                        &mut pb, fid, face, center, axis, major_r, minor_r, &edge_segs,
                    );
                }
            }
        }

        pb.finish(scene);
    }

    /// Deterministically discretize a single `CoEdge` into ordered points `[start .. end]` (inclusive).
    pub(crate) fn sample_coedge_inclusive(&self, ce: CoEdge, edge_segs: &[usize]) -> Vec<Vec3> {
        let edge = &self.edges[ce.edge_id as usize];
        let p_start = self.vertices[edge.start as usize].pos;
        let p_end = self.vertices[edge.end as usize].pos;
        let segs = edge_segs[ce.edge_id as usize].max(1);

        let mut pts = match edge.curve {
            EdgeCurve::Line => vec![p_start, p_end],
            EdgeCurve::Circle {
                center,
                axis,
                u_axis,
                radius,
                full_circle,
                sweep_rad,
            } => {
                let ax = axis.normalize();
                let u = u_axis.normalize();
                let v = ax.cross(u).normalize();
                let mut out = Vec::with_capacity(segs + 1);
                out.push(p_start);
                for k in 1..segs {
                    let a = sweep_rad * (k as f32 / segs as f32);
                    out.push(
                        center
                            .add(u.scale(radius * a.cos()))
                            .add(v.scale(radius * a.sin())),
                    );
                }
                if full_circle {
                    out.push(p_start);
                } else {
                    out.push(p_end);
                }
                out
            }
        };

        if ce.reversed {
            pts.reverse();
        }
        pts
    }

    /// Sample a closed `FaceLoop` into a cyclic vertex ring (without repeating the first vertex).
    fn sample_loop_ring(&self, lp: &FaceLoop, edge_segs: &[usize]) -> Vec<Vec3> {
        let mut ring = Vec::new();
        for &ce in &lp.coedges {
            let pts = self.sample_coedge_inclusive(ce, edge_segs);
            if pts.len() >= 2 {
                ring.extend_from_slice(&pts[..pts.len() - 1]);
            }
        }
        ring
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_plane_face(
        &self,
        pb: &mut crate::builder::PartBuilder,
        fid: u32,
        face: &BRepFace,
        origin: Vec3,
        normal: Vec3,
        u_axis: Vec3,
        edge_segs: &[usize],
    ) {
        let n = normal.normalize();

        // Zero-allocation fast path for simple single-loop straight-edged triangles & convex quads
        if face.loops.len() == 1 {
            let ces = &face.loops[0].coedges;
            if ces.len() == 3
                && ces
                    .iter()
                    .all(|ce| matches!(self.edges[ce.edge_id as usize].curve, EdgeCurve::Line))
            {
                let vpos = |ce: CoEdge| {
                    let e = &self.edges[ce.edge_id as usize];
                    let vid = if ce.reversed { e.end } else { e.start };
                    self.vertices[vid as usize].pos
                };
                let p0 = vpos(ces[0]);
                let p1 = vpos(ces[1]);
                let p2 = vpos(ces[2]);
                if p1.sub(p0).cross(p2.sub(p0)).dot(n) >= 0.0 {
                    pb.push_tri(fid, p0, p1, p2, n, n, n);
                } else {
                    pb.push_tri(fid, p0, p2, p1, n, n, n);
                }
                return;
            }
            if ces.len() == 4
                && ces
                    .iter()
                    .all(|ce| matches!(self.edges[ce.edge_id as usize].curve, EdgeCurve::Line))
            {
                let vpos = |ce: CoEdge| {
                    let e = &self.edges[ce.edge_id as usize];
                    let vid = if ce.reversed { e.end } else { e.start };
                    self.vertices[vid as usize].pos
                };
                let p0 = vpos(ces[0]);
                let p1 = vpos(ces[1]);
                let p2 = vpos(ces[2]);
                let p3 = vpos(ces[3]);
                let c0 = p1.sub(p0).cross(p2.sub(p1)).dot(n);
                let c1 = p2.sub(p1).cross(p3.sub(p2)).dot(n);
                let c2 = p3.sub(p2).cross(p0.sub(p3)).dot(n);
                let c3 = p0.sub(p3).cross(p1.sub(p0)).dot(n);
                if c0 >= -1e-6 && c1 >= -1e-6 && c2 >= -1e-6 && c3 >= -1e-6 {
                    pb.push_tri(fid, p0, p1, p2, n, n, n);
                    pb.push_tri(fid, p0, p2, p3, n, n, n);
                    return;
                }
                if c0 <= 1e-6 && c1 <= 1e-6 && c2 <= 1e-6 && c3 <= 1e-6 {
                    pb.push_tri(fid, p0, p2, p1, n, n, n);
                    pb.push_tri(fid, p0, p3, p2, n, n, n);
                    return;
                }
            }
        }

        let u = u_axis.sub(n.scale(u_axis.dot(n))).normalize();
        let v = n.cross(u).normalize();

        let to_2d = |p: Vec3| -> Vec2 {
            let d = p.sub(origin);
            Vec2::new(d.dot(u), d.dot(v))
        };

        // Keep exact 3D vertex lookup keyed by 2D point index via parallel arrays so we emit
        // bit-identical 3D boundary coordinates (ZERO projection rounding drift!).
        let mut outer_3d: Vec<Vec3> = Vec::new();
        let mut holes_3d: Vec<Vec<Vec3>> = Vec::new();

        for lp in &face.loops {
            let ring = self.sample_loop_ring(lp, edge_segs);
            if ring.len() < 3 {
                continue;
            }
            if lp.is_outer && outer_3d.is_empty() {
                outer_3d = ring;
            } else {
                holes_3d.push(ring);
            }
        }
        if outer_3d.is_empty() {
            if let Some(first) = holes_3d.first().cloned() {
                outer_3d = first;
                holes_3d.remove(0);
            } else {
                return;
            }
        }

        // Map quantized 2D coordinates back to exact original 3D boundary vertices
        let mut lookup_3d: HashMap<(i64, i64), Vec3> = HashMap::new();
        let q2 = |q: Vec2| -> (i64, i64) {
            (
                (q.x as f64 * 100_000.0).round() as i64,
                (q.y as f64 * 100_000.0).round() as i64,
            )
        };

        let outer_2d: Vec<Vec2> = outer_3d
            .iter()
            .map(|&p| {
                let q = to_2d(p);
                lookup_3d.entry(q2(q)).or_insert(p);
                q
            })
            .collect();
        let holes_2d: Vec<Vec<Vec2>> = holes_3d
            .iter()
            .map(|h| {
                h.iter()
                    .map(|&p| {
                        let q = to_2d(p);
                        lookup_3d.entry(q2(q)).or_insert(p);
                        q
                    })
                    .collect()
            })
            .collect();

        let tris_2d = triangulate_polygon_with_holes(&outer_2d, &holes_2d);
        for [a, b, c] in tris_2d {
            let p0 = lookup_3d
                .get(&q2(a))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(a.x)).add(v.scale(a.y)));
            let p1 = lookup_3d
                .get(&q2(b))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(b.x)).add(v.scale(b.y)));
            let p2 = lookup_3d
                .get(&q2(c))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(c.x)).add(v.scale(c.y)));

            // Guarantee triangle normal aligns with exact analytic face normal `n`
            let tri_n = p1.sub(p0).cross(p2.sub(p0));
            if tri_n.dot(n) >= 0.0 {
                pb.push_tri(fid, p0, p1, p2, n, n, n);
            } else {
                pb.push_tri(fid, p0, p2, p1, n, n, n);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_cylinder_face(
        &self,
        pb: &mut crate::builder::PartBuilder,
        fid: u32,
        face: &BRepFace,
        origin: Vec3,
        axis: Vec3,
        _radius: f32,
        inward: bool,
        edge_segs: &[usize],
    ) {
        let ax = axis.normalize();
        let rad_normal = |p: Vec3| -> Vec3 {
            let d = p.sub(origin);
            let radial = d.sub(ax.scale(d.dot(ax))).normalize();
            if inward { radial.scale(-1.0) } else { radial }
        };

        // Case A: Full 360-degree cylinder bounded by 2 circular loops
        if face.loops.len() == 2
            && face.loops[0].coedges.len() == 1
            && face.loops[1].coedges.len() == 1
        {
            let mut r0 = self.sample_loop_ring(&face.loops[0], edge_segs);
            let mut r1 = self.sample_loop_ring(&face.loops[1], edge_segs);
            if r0.len() >= 3 && r0.len() == r1.len() {
                align_ring_pair(&mut r0, &mut r1, origin, ax);
                let n = r0.len();
                for i in 0..n {
                    let j = (i + 1) % n;
                    let p00 = r0[i];
                    let p01 = r0[j];
                    let p11 = r1[j];
                    let p10 = r1[i];
                    let n0 = rad_normal(p00);
                    let n1 = rad_normal(p01);
                    let tri_n = p01.sub(p00).cross(p11.sub(p00));
                    if tri_n.dot(n0.add(n1)) >= 0.0 {
                        pb.push_quad_smooth(fid, p00, p01, p11, p10, n0, n1, n1, n0);
                    } else {
                        pb.push_quad_smooth(fid, p00, p10, p11, p01, n0, n0, n1, n1);
                    }
                }
                return;
            }
        }

        // Case B: Partial cylinder face (1 outer loop with 2 circular arcs + 2 straight axial lines)
        if let Some(lp) = face.loops.first() {
            let arcs: Vec<Vec<Vec3>> = lp
                .coedges
                .iter()
                .filter(|ce| {
                    matches!(
                        self.edges[ce.edge_id as usize].curve,
                        EdgeCurve::Circle { .. }
                    )
                })
                .map(|&ce| self.sample_coedge_inclusive(ce, edge_segs))
                .collect();
            if arcs.len() == 2 && arcs[0].len() == arcs[1].len() && arcs[0].len() >= 2 {
                let a = &arcs[0];
                // Second arc runs opposite around the face loop, so reverse it to align parameter u
                let mut b = arcs[1].clone();
                if a[0].sub(b[0]).len_sq() > a[0].sub(*b.last().unwrap()).len_sq() {
                    b.reverse();
                }
                for i in 0..(a.len() - 1) {
                    let p00 = a[i];
                    let p01 = a[i + 1];
                    let p11 = b[i + 1];
                    let p10 = b[i];
                    let n0 = rad_normal(p00);
                    let n1 = rad_normal(p01);
                    let tri_n = p01.sub(p00).cross(p11.sub(p00));
                    if tri_n.dot(n0.add(n1)) >= 0.0 {
                        pb.push_quad_smooth(fid, p00, p01, p11, p10, n0, n1, n1, n0);
                    } else {
                        pb.push_quad_smooth(fid, p00, p10, p11, p01, n0, n0, n1, n1);
                    }
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_cone_face(
        &self,
        pb: &mut crate::builder::PartBuilder,
        fid: u32,
        face: &BRepFace,
        origin: Vec3,
        axis: Vec3,
        r_bottom: f32,
        r_top: f32,
        height: f32,
        inward: bool,
        edge_segs: &[usize],
    ) {
        let ax = axis.normalize();
        let dr = r_top - r_bottom;
        let cone_normal = |p: Vec3| -> Vec3 {
            let d = p.sub(origin);
            let radial = d.sub(ax.scale(d.dot(ax))).normalize();
            // Outward slope normal for r(z) = r_bottom + (dr/height)*z is (height * radial - dr * ax)
            let raw = radial.scale(height).sub(ax.scale(dr)).normalize();
            if inward { raw.scale(-1.0) } else { raw }
        };

        // Case A: Full 360-degree conical frustum (2 circular loops)
        if face.loops.len() == 2
            && face.loops[0].coedges.len() == 1
            && face.loops[1].coedges.len() == 1
        {
            let mut r0 = self.sample_loop_ring(&face.loops[0], edge_segs);
            let mut r1 = self.sample_loop_ring(&face.loops[1], edge_segs);
            if r0.len() >= 3 && r0.len() == r1.len() {
                align_ring_pair(&mut r0, &mut r1, origin, ax);
                let n = r0.len();
                for i in 0..n {
                    let j = (i + 1) % n;
                    let p00 = r0[i];
                    let p01 = r0[j];
                    let p11 = r1[j];
                    let p10 = r1[i];
                    let n0 = cone_normal(p00);
                    let n1 = cone_normal(p01);
                    let tri_n = p01.sub(p00).cross(p11.sub(p00));
                    if tri_n.dot(n0.add(n1)) >= 0.0 {
                        pb.push_quad_smooth(fid, p00, p01, p11, p10, n0, n1, n1, n0);
                    } else {
                        pb.push_quad_smooth(fid, p00, p10, p11, p01, n0, n0, n1, n1);
                    }
                }
                return;
            }
        }

        // Case B: Pointed full cone (1 circular base loop + apex on axis)
        if face.loops.len() == 1 && face.loops[0].coedges.len() == 1 {
            let ring = self.sample_loop_ring(&face.loops[0], edge_segs);
            let apex = if r_top <= 1e-5 {
                origin.add(ax.scale(height))
            } else {
                origin
            };
            let n = ring.len();
            for i in 0..n {
                let j = (i + 1) % n;
                let p0 = ring[i];
                let p1 = ring[j];
                let n0 = cone_normal(p0);
                let n1 = cone_normal(p1);
                let n_apex = n0.add(n1).normalize();
                let tri_n = p1.sub(p0).cross(apex.sub(p0));
                if tri_n.dot(n_apex) >= 0.0 {
                    pb.push_tri(fid, p0, p1, apex, n0, n1, n_apex);
                } else {
                    pb.push_tri(fid, p0, apex, p1, n0, n_apex, n1);
                }
            }
            return;
        }

        // Case C: Partial conical sweep (1 outer loop with 2 arcs + 2 straight lines, or 1 arc + 2 lines to apex)
        if let Some(lp) = face.loops.first() {
            let arcs: Vec<Vec<Vec3>> = lp
                .coedges
                .iter()
                .filter(|ce| {
                    matches!(
                        self.edges[ce.edge_id as usize].curve,
                        EdgeCurve::Circle { .. }
                    )
                })
                .map(|&ce| self.sample_coedge_inclusive(ce, edge_segs))
                .collect();
            if arcs.len() == 2 && arcs[0].len() == arcs[1].len() && arcs[0].len() >= 2 {
                let a = &arcs[0];
                let mut b = arcs[1].clone();
                if a[0].sub(b[0]).len_sq() > a[0].sub(*b.last().unwrap()).len_sq() {
                    b.reverse();
                }
                for i in 0..(a.len() - 1) {
                    let p00 = a[i];
                    let p01 = a[i + 1];
                    let p11 = b[i + 1];
                    let p10 = b[i];
                    let n0 = cone_normal(p00);
                    let n1 = cone_normal(p01);
                    let tri_n = p01.sub(p00).cross(p11.sub(p00));
                    if tri_n.dot(n0.add(n1)) >= 0.0 {
                        pb.push_quad_smooth(fid, p00, p01, p11, p10, n0, n1, n1, n0);
                    } else {
                        pb.push_quad_smooth(fid, p00, p10, p11, p01, n0, n0, n1, n1);
                    }
                }
            } else if arcs.len() == 1 && arcs[0].len() >= 2 {
                let a = &arcs[0];
                let apex = if r_top <= 1e-5 {
                    origin.add(ax.scale(height))
                } else {
                    origin
                };
                for i in 0..(a.len() - 1) {
                    let p0 = a[i];
                    let p1 = a[i + 1];
                    let n0 = cone_normal(p0);
                    let n1 = cone_normal(p1);
                    let n_ap = n0.add(n1).normalize();
                    let tri_n = p1.sub(p0).cross(apex.sub(p0));
                    if tri_n.dot(n_ap) >= 0.0 {
                        pb.push_tri(fid, p0, p1, apex, n0, n1, n_ap);
                    } else {
                        pb.push_tri(fid, p0, apex, p1, n0, n_ap, n1);
                    }
                }
            }
        }
    }

    fn tessellate_sphere_face(
        &self,
        pb: &mut crate::builder::PartBuilder,
        fid: u32,
        face: &BRepFace,
        center: Vec3,
        radius: f32,
        edge_segs: &[usize],
    ) {
        let Some(lp) = face.loops.first() else {
            return;
        };
        let Some(&ce) = lp.coedges.first() else {
            return;
        };
        let edge = &self.edges[ce.edge_id as usize];
        let ax = match edge.curve {
            EdgeCurve::Circle { axis, .. } => axis.normalize(),
            _ => Vec3::Z,
        };
        let eq_ring = self.sample_loop_ring(lp, edge_segs);
        let n_lon = eq_ring.len();
        if n_lon < 3 {
            return;
        }
        // North hemisphere: coedge.reversed == false -> pole along +ax
        // South hemisphere: coedge.reversed == true  -> pole along -ax
        let hemi_sign = if ce.reversed { -1.0f32 } else { 1.0f32 };
        let pole_dir = ax.scale(hemi_sign);
        let pole = center.add(pole_dir.scale(radius));
        let n_lat = (n_lon / 4).clamp(4, 24);

        let mut rings: Vec<Vec<Vec3>> = Vec::with_capacity(n_lat);
        rings.push(eq_ring);
        for lat in 1..n_lat {
            let phi = FRAC_PI_2 * (lat as f32 / n_lat as f32);
            let cp = phi.cos();
            let sp = phi.sin();
            let mut r = Vec::with_capacity(n_lon);
            for &ep in &rings[0] {
                let rad_dir = ep.sub(center).normalize();
                r.push(
                    center
                        .add(rad_dir.scale(radius * cp))
                        .add(pole_dir.scale(radius * sp)),
                );
            }
            rings.push(r);
        }

        // Latitude bands
        for lat in 0..(n_lat - 1) {
            for i in 0..n_lon {
                let j = (i + 1) % n_lon;
                let p00 = rings[lat][i];
                let p01 = rings[lat][j];
                let p11 = rings[lat + 1][j];
                let p10 = rings[lat + 1][i];
                let n00 = p00.sub(center).normalize();
                let n01 = p01.sub(center).normalize();
                let n11 = p11.sub(center).normalize();
                let n10 = p10.sub(center).normalize();
                let tri_n = p01.sub(p00).cross(p11.sub(p00));
                if tri_n.dot(n00) >= 0.0 {
                    pb.push_quad_smooth(fid, p00, p01, p11, p10, n00, n01, n11, n10);
                } else {
                    pb.push_quad_smooth(fid, p00, p10, p11, p01, n00, n10, n11, n01);
                }
            }
        }

        // Polar triangle cap
        let top_ring = rings.last().unwrap();
        for i in 0..n_lon {
            let j = (i + 1) % n_lon;
            let p0 = top_ring[i];
            let p1 = top_ring[j];
            let n0 = p0.sub(center).normalize();
            let n1 = p1.sub(center).normalize();
            let tri_n = p1.sub(p0).cross(pole.sub(p0));
            if tri_n.dot(pole_dir) >= 0.0 {
                pb.push_tri(fid, p0, p1, pole, n0, n1, pole_dir);
            } else {
                pb.push_tri(fid, p0, pole, p1, n0, pole_dir, n1);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_torus_face(
        &self,
        pb: &mut crate::builder::PartBuilder,
        fid: u32,
        face: &BRepFace,
        center: Vec3,
        axis: Vec3,
        major_r: f32,
        minor_r: f32,
        edge_segs: &[usize],
    ) {
        if face.loops.len() < 2 {
            return;
        }
        let ax = axis.normalize();
        // Identify outer equator ring (radius ~ major_r + minor_r) and inner equator ring (radius ~ major_r - minor_r)
        let ce0 = face.loops[0].coedges[0];
        let ce1 = face.loops[1].coedges[0];
        let r0_is_outer = match self.edges[ce0.edge_id as usize].curve {
            EdgeCurve::Circle { radius, .. } => radius > major_r,
            _ => true,
        };
        let (outer_lp, inner_lp, upper_half) = if r0_is_outer {
            (&face.loops[0], &face.loops[1], !ce0.reversed)
        } else {
            (&face.loops[1], &face.loops[0], !ce1.reversed)
        };

        let mut outer_ring = self.sample_loop_ring(outer_lp, edge_segs);
        let mut inner_ring = self.sample_loop_ring(inner_lp, edge_segs);
        let n_maj = outer_ring.len();
        if n_maj < 3 || inner_ring.len() != n_maj {
            return;
        }
        align_ring_pair(&mut outer_ring, &mut inner_ring, center, ax);

        let n_min = (n_maj / 2).clamp(8, 32);
        let sign = if upper_half { 1.0f32 } else { -1.0f32 };

        let mut rings: Vec<Vec<(Vec3, Vec3)>> = Vec::with_capacity(n_min + 1);
        for k in 0..=n_min {
            let mut row = Vec::with_capacity(n_maj);
            let phi = PI * (k as f32 / n_min as f32);
            let cp = phi.cos();
            let sp = sign * phi.sin();
            for i in 0..n_maj {
                let rad_dir = outer_ring[i]
                    .sub(center)
                    .sub(ax.scale(outer_ring[i].sub(center).dot(ax)))
                    .normalize();
                let nrm = rad_dir.scale(cp).add(ax.scale(sp)).normalize();
                let pos = if k == 0 {
                    outer_ring[i]
                } else if k == n_min {
                    inner_ring[i]
                } else {
                    center
                        .add(rad_dir.scale(major_r + minor_r * cp))
                        .add(ax.scale(minor_r * sp))
                };
                row.push((pos, nrm));
            }
            rings.push(row);
        }

        for k in 0..n_min {
            for i in 0..n_maj {
                let j = (i + 1) % n_maj;
                let (p00, n00) = rings[k][i];
                let (p01, n01) = rings[k][j];
                let (p11, n11) = rings[k + 1][j];
                let (p10, n10) = rings[k + 1][i];
                let tri_n = p01.sub(p00).cross(p11.sub(p00));
                if tri_n.dot(n00.add(n11)) >= 0.0 {
                    pb.push_quad_smooth(fid, p00, p01, p11, p10, n00, n01, n11, n10);
                } else {
                    pb.push_quad_smooth(fid, p00, p10, p11, p01, n00, n10, n11, n01);
                }
            }
        }
    }
}

/// Adaptive angular discretization: `dtheta = 2 * acos(1 - chord_tol / r)`, clamped to `16..=96`
/// segments for full 360° circles (and proportional `4..=96` for partial arcs).
pub fn adaptive_circle_segments(radius: f32, sweep_rad: f32, chord_tol_mm: f32) -> usize {
    let r = radius.max(1e-3);
    let max_tol = (r * 0.25).max(1e-4);
    let tol = chord_tol_mm.clamp(1e-4, max_tol);
    let cos_half = (1.0 - tol / r).clamp(-1.0, 1.0);
    let dtheta = 2.0 * cos_half.acos();
    let full = if dtheta > 1e-4 {
        (TAU / dtheta).ceil() as usize
    } else {
        96
    };
    let full_clamped = full.clamp(16, 96);
    if sweep_rad >= TAU - 1e-3 {
        full_clamped
    } else {
        let frac = (sweep_rad / TAU).clamp(0.01, 1.0);
        ((full_clamped as f32 * frac).ceil() as usize).clamp(4, 96)
    }
}

/// Align two circular vertex rings around `(origin, axis)` so vertex `i` of `r0` lies directly
/// opposite vertex `i` of `r1` with identical circumferential orientation (zero twist!).
fn align_ring_pair(r0: &mut [Vec3], r1: &mut [Vec3], origin: Vec3, axis: Vec3) {
    let n = r0.len();
    if n < 3 || r1.len() != n {
        return;
    }
    let (u, v) = ortho_basis(axis);
    let angle_of = |p: Vec3| -> f32 {
        let d = p.sub(origin);
        d.dot(v).atan2(d.dot(u))
    };

    let signed_step = |ring: &[Vec3]| -> f32 {
        let mut da = angle_of(ring[1]) - angle_of(ring[0]);
        while da > PI {
            da -= TAU;
        }
        while da < -PI {
            da += TAU;
        }
        da
    };

    if signed_step(r0) * signed_step(r1) < 0.0 {
        r1.reverse();
    }

    let a0 = angle_of(r0[0]);
    let mut best_shift = 0usize;
    let mut best_err = f32::INFINITY;
    for (idx, &p) in r1.iter().enumerate() {
        let mut da = (angle_of(p) - a0).abs();
        if da > PI {
            da = TAU - da;
        }
        if da < best_err {
            best_err = da;
            best_shift = idx;
        }
    }
    r1.rotate_left(best_shift);
}

/// Construct a deterministic right-handed orthonormal basis `(u, v)` perpendicular to `axis`.
pub(crate) fn ortho_basis(axis: Vec3) -> (Vec3, Vec3) {
    let ax = axis.normalize();
    let ref_v = if ax.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
    let u = ax.cross(ref_v).normalize();
    let v = ax.cross(u).normalize();
    (u, v)
}
