use parts_geom::{PartInstance, PartKind, SceneMesh, SurfaceKind};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet, VecDeque};
use std::fmt::Write as FmtWrite;
use std::fs;
use std::path::{Path, PathBuf};

/// Millimeters to meters conversion factor (`1 mm = 1e-3 m`).
const MM_TO_M: f64 = 1.0e-3;

/// Exact analytical 3D rigid-body mass, center of mass, and symmetric 3x3 inertia tensor
/// computed about the link's center of mass in SI units (`kg`, `m`, `kg*m^2`).
///
/// Off-diagonal products follow the ROS / MuJoCo / Isaac Sim URDF convention:
/// `ixy = -∫ rho * x * y dV`, `ixz = -∫ rho * x * z dV`, `iyz = -∫ rho * y * z dV`.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct RigidInertia {
    pub volume_m3: f64,
    pub mass_kg: f64,
    /// Center of mass in world meters.
    pub com_m: [f64; 3],
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
    pub ixy: f64,
    pub ixz: f64,
    pub iyz: f64,
}

impl RigidInertia {
    /// Verify Sylvester's criterion and triangle inequalities for a physically valid inertia tensor.
    pub fn is_positive_definite(&self) -> bool {
        check_inertia_positive_definite(
            self.ixx, self.iyy, self.izz, self.ixy, self.ixz, self.iyz,
        )
        .is_ok()
    }
}

/// Supported URDF joint kinematics types.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum UrdfJointType {
    Revolute,
    Prismatic,
    Continuous,
    Fixed,
}

impl UrdfJointType {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Revolute => "revolute",
            Self::Prismatic => "prismatic",
            Self::Continuous => "continuous",
            Self::Fixed => "fixed",
        }
    }
}

/// Kinematic & dynamic joint limits for `revolute` (rad) and `prismatic` (m) URDF joints.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct UrdfJointLimit {
    pub lower: f64,
    pub upper: f64,
    pub effort: f64,
    pub velocity: f64,
}

/// Specification of one kinematic joint connecting `parent_link -> child_link`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UrdfJointSpec {
    pub name: String,
    pub joint_type: UrdfJointType,
    pub parent_link: String,
    pub child_link: String,
    /// Joint pivot origin expressed in the parent link's local frame (meters).
    pub origin_xyz_m: [f64; 3],
    /// Joint fixed orientation RPY in radians.
    pub origin_rpy_rad: [f64; 3],
    /// Unit motion axis in joint frame (`revolute`, `continuous`, `prismatic`).
    pub axis_xyz: [f64; 3],
    /// Required for `revolute` and `prismatic` joints.
    pub limit: Option<UrdfJointLimit>,
}

/// Exported link metadata, SI inertia, and binary STL mesh payload (in meters, link-local frame).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UrdfLinkMesh {
    pub link_name: String,
    pub part_id: u32,
    pub material_name: String,
    pub color_rgba: [f32; 4],
    pub mesh_filename: String,
    pub inertia: RigidInertia,
    pub com_local_m: [f64; 3],
    pub frame_world_m: [f64; 3],
    pub stl_bytes: Vec<u8>,
}

/// Strict validation report returned by `validate_urdf`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UrdfValidationReport {
    pub robot_name: String,
    pub root_link: String,
    pub link_count: usize,
    pub joint_count: usize,
    pub total_mass_kg: f64,
    pub revolute_joints: usize,
    pub continuous_joints: usize,
    pub prismatic_joints: usize,
    pub fixed_joints: usize,
}

/// Complete in-memory URDF package containing XML, per-link SI binary STLs, and validation status.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UrdfPackage {
    pub robot_name: String,
    pub urdf_xml: String,
    pub root_link: String,
    pub links: Vec<UrdfLinkMesh>,
    pub joints: Vec<UrdfJointSpec>,
    pub validation: UrdfValidationReport,
}

/// Paths written to disk by `write_urdf_bundle`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UrdfBundleReport {
    pub urdf_path: PathBuf,
    pub mesh_stl_paths: Vec<PathBuf>,
    pub assembly_3mf_path: PathBuf,
    pub validation: UrdfValidationReport,
}

// ============================================================================
// Exact Signed-Tetrahedron 3D Inertia Tensor Integration (Eberly / Tonon)
// ============================================================================

/// Infer realistic SI material density (`kg/m^3`) from a `PartInstance`'s material tag or mesh mass.
pub fn part_density_kg_m3(part: &PartInstance) -> f64 {
    if part.volume_mm3 > 1e-3 && part.mass_g > 1e-6 {
        let derived = (f64::from(part.mass_g) / f64::from(part.volume_mm3)) * 1.0e6;
        if (100.0..=25_000.0).contains(&derived) {
            return derived;
        }
    }
    material_density_kg_m3(&part.material)
}

/// Lookup nominal engineering density (`kg/m^3`) by material name.
pub fn material_density_kg_m3(material: &str) -> f64 {
    let m = material.to_ascii_lowercase();
    if m.contains("copper") || m.contains("cu-110") {
        8940.0
    } else if m.contains("brass") {
        8530.0
    } else if m.contains("304") || m.contains("stainless") {
        8000.0
    } else if m.contains("steel") || m.contains("oxide") || m.contains("chrome") {
        7850.0
    } else if m.contains("5052") {
        2680.0
    } else if m.contains("6061") || m.contains("alumin") {
        2700.0
    } else if m.contains("pla") {
        1240.0
    } else if m.contains("abs") || m.contains("asa") {
        1050.0
    } else if m.contains("nylon") || m.contains("pa12") {
        1010.0
    } else if m.contains("tpu") {
        1210.0
    } else {
        1270.0 // PETG default
    }
}

/// Compute exact analytical closed-mesh volume, mass (`kg`), center of mass (`m`), and 3x3
/// symmetric inertia tensor (`kg*m^2`) about the part's center of mass using signed-tetrahedron
/// canonical integration in `f64` (Eberly / Tonon formulas).
pub fn compute_mesh_inertia_kg_m2(
    mesh: &SceneMesh,
    part_id: u32,
    density_kg_m3: f64,
) -> RigidInertia {
    let rho = density_kg_m3.max(1.0);
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if v0.part_id != part_id {
            continue;
        }
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        tris.push([
            [
                f64::from(v0.pos[0]) * MM_TO_M,
                f64::from(v0.pos[1]) * MM_TO_M,
                f64::from(v0.pos[2]) * MM_TO_M,
            ],
            [
                f64::from(v1.pos[0]) * MM_TO_M,
                f64::from(v1.pos[1]) * MM_TO_M,
                f64::from(v1.pos[2]) * MM_TO_M,
            ],
            [
                f64::from(v2.pos[0]) * MM_TO_M,
                f64::from(v2.pos[1]) * MM_TO_M,
                f64::from(v2.pos[2]) * MM_TO_M,
            ],
        ]);
    }

    if tris.is_empty() {
        return fallback_aabb_inertia(mesh, part_id, rho);
    }

    // Shift by reference point (first vertex) to avoid catastrophic cancellation far from origin
    let ref_p = tris[0][0];

    let mut vol6 = 0.0_f64; // 6 * signed volume
    let mut com_num = [0.0_f64; 3]; // 24 * ∫ r dV
    let mut m_xx = 0.0_f64; // ∫ x^2 dV
    let mut m_yy = 0.0_f64; // ∫ y^2 dV
    let mut m_zz = 0.0_f64; // ∫ z^2 dV
    let mut m_xy = 0.0_f64; // ∫ x*y dV
    let mut m_xz = 0.0_f64; // ∫ x*z dV
    let mut m_yz = 0.0_f64; // ∫ y*z dV

    for &[p0, p1, p2] in &tris {
        let a = [p0[0] - ref_p[0], p0[1] - ref_p[1], p0[2] - ref_p[2]];
        let b = [p1[0] - ref_p[0], p1[1] - ref_p[1], p1[2] - ref_p[2]];
        let c = [p2[0] - ref_p[0], p2[1] - ref_p[1], p2[2] - ref_p[2]];

        // Signed determinant det = a . (b x c) = 6 * V_tet
        let bx_cy_bz_cx = [
            b[1] * c[2] - b[2] * c[1],
            b[2] * c[0] - b[0] * c[2],
            b[0] * c[1] - b[1] * c[0],
        ];
        let det = a[0] * bx_cy_bz_cx[0] + a[1] * bx_cy_bz_cx[1] + a[2] * bx_cy_bz_cx[2];
        if det.abs() < 1e-24 {
            continue;
        }

        vol6 += det;
        com_num[0] += det * (a[0] + b[0] + c[0]);
        com_num[1] += det * (a[1] + b[1] + c[1]);
        com_num[2] += det * (a[2] + b[2] + c[2]);

        let d60 = det / 60.0;
        let d120 = det / 120.0;

        m_xx += d60
            * (a[0] * a[0]
                + b[0] * b[0]
                + c[0] * c[0]
                + a[0] * b[0]
                + b[0] * c[0]
                + c[0] * a[0]);
        m_yy += d60
            * (a[1] * a[1]
                + b[1] * b[1]
                + c[1] * c[1]
                + a[1] * b[1]
                + b[1] * c[1]
                + c[1] * a[1]);
        m_zz += d60
            * (a[2] * a[2]
                + b[2] * b[2]
                + c[2] * c[2]
                + a[2] * b[2]
                + b[2] * c[2]
                + c[2] * a[2]);

        m_xy += d120
            * (2.0 * (a[0] * a[1] + b[0] * b[1] + c[0] * c[1])
                + a[0] * b[1]
                + b[0] * a[1]
                + b[0] * c[1]
                + c[0] * b[1]
                + c[0] * a[1]
                + a[0] * c[1]);
        m_xz += d120
            * (2.0 * (a[0] * a[2] + b[0] * b[2] + c[0] * c[2])
                + a[0] * b[2]
                + b[0] * a[2]
                + b[0] * c[2]
                + c[0] * b[2]
                + c[0] * a[2]
                + a[0] * c[2]);
        m_yz += d120
            * (2.0 * (a[1] * a[2] + b[1] * b[2] + c[1] * c[2])
                + a[1] * b[2]
                + b[1] * a[2]
                + b[1] * c[2]
                + c[1] * b[2]
                + c[1] * a[2]
                + a[1] * c[2]);
    }

    if vol6.abs() < 1e-18 {
        return fallback_aabb_inertia(mesh, part_id, rho);
    }

    // Handle inverted winding gracefully so mass & inertia stay strictly positive
    let sign = if vol6 < 0.0 { -1.0 } else { 1.0 };
    let volume_m3 = (vol6 * sign) / 6.0;
    let mass_kg = rho * volume_m3;

    // COM relative to ref_p: (∫ r dV) / V = ((com_num * sign) / 24) / ((vol6 * sign) / 6) = com_num / (4 * vol6)
    let cx = com_num[0] / (4.0 * vol6);
    let cy = com_num[1] / (4.0 * vol6);
    let cz = com_num[2] / (4.0 * vol6);

    // Parallel-axis shift of covariance tensor from ref_p to COM
    let c_xx = rho * (m_xx * sign) - mass_kg * cx * cx;
    let c_yy = rho * (m_yy * sign) - mass_kg * cy * cy;
    let c_zz = rho * (m_zz * sign) - mass_kg * cz * cz;
    let c_xy = rho * (m_xy * sign) - mass_kg * cx * cy;
    let c_xz = rho * (m_xz * sign) - mass_kg * cx * cz;
    let c_yz = rho * (m_yz * sign) - mass_kg * cy * cz;

    let ixx = (c_yy + c_zz).max(1e-12);
    let iyy = (c_xx + c_zz).max(1e-12);
    let izz = (c_xx + c_yy).max(1e-12);
    let ixy = -c_xy;
    let ixz = -c_xz;
    let iyz = -c_yz;

    let inertia = RigidInertia {
        volume_m3,
        mass_kg,
        com_m: [ref_p[0] + cx, ref_p[1] + cy, ref_p[2] + cz],
        ixx,
        iyy,
        izz,
        ixy,
        ixz,
        iyz,
    };

    if inertia.is_positive_definite() {
        inertia
    } else {
        fallback_aabb_inertia(mesh, part_id, rho)
    }
}

fn fallback_aabb_inertia(mesh: &SceneMesh, part_id: u32, density_kg_m3: f64) -> RigidInertia {
    let bounds = mesh
        .parts
        .iter()
        .find(|p| p.part_id == part_id)
        .map(|p| p.bounds)
        .unwrap_or(mesh.bounds);
    let sz = bounds.size();
    let sx = (f64::from(sz.x) * MM_TO_M).max(1e-3);
    let sy = (f64::from(sz.y) * MM_TO_M).max(1e-3);
    let sz_m = (f64::from(sz.z) * MM_TO_M).max(1e-3);
    let vol = sx * sy * sz_m;
    let mass = (density_kg_m3 * vol).max(1e-6);
    let c = bounds.center();
    RigidInertia {
        volume_m3: vol,
        mass_kg: mass,
        com_m: [
            f64::from(c.x) * MM_TO_M,
            f64::from(c.y) * MM_TO_M,
            f64::from(c.z) * MM_TO_M,
        ],
        ixx: (mass * (sy * sy + sz_m * sz_m) / 12.0).max(1e-11),
        iyy: (mass * (sx * sx + sz_m * sz_m) / 12.0).max(1e-11),
        izz: (mass * (sx * sx + sy * sy) / 12.0).max(1e-11),
        ixy: 0.0,
        ixz: 0.0,
        iyz: 0.0,
    }
}

// ============================================================================
// Automatic Kinematic Tree Inference (`infer_urdf_joints`)
// ============================================================================

/// Build exact [`UrdfJointSpec`] kinematic joints directly from declarative `.parts`
/// [`parts_lang::JointDecl`] definitions (`revolute`, `prismatic`, `helical`, `fixed`),
/// converting world-space mm origins into parent-link-local meter origins, normalizing axes,
/// converting degree/mm range limits into SI radians/meters, and preserving acyclic tree validity.
pub fn urdf_joints_from_decls(
    decls: &[parts_lang::JointDecl],
    mesh: &SceneMesh,
) -> Vec<UrdfJointSpec> {
    if decls.is_empty() || mesh.parts.len() <= 1 {
        return Vec::new();
    }

    let link_names = assign_unique_link_names(&mesh.parts);
    let name_to_part: HashMap<String, usize> = link_names
        .iter()
        .enumerate()
        .map(|(i, n)| (n.clone(), i))
        .collect();

    // Resolve each declared joint to canonical link names and world origin in meters,
    // enforcing single-parent tree uniqueness and rejecting self-loops / cycles.
    struct PendingJoint {
        name: String,
        joint_type: UrdfJointType,
        parent: String,
        child: String,
        world_origin_m: [f64; 3],
        axis_xyz: [f64; 3],
        limit: Option<UrdfJointLimit>,
    }

    let mut used_names: HashSet<String> = HashSet::new();
    let mut parent_of: HashMap<String, String> = HashMap::new();
    let mut pending: Vec<PendingJoint> = Vec::with_capacity(decls.len());

    for (idx, d) in decls.iter().enumerate() {
        let parent = resolve_link_name(&d.parent, &name_to_part);
        let child = resolve_link_name(&d.child, &name_to_part);
        if !name_to_part.contains_key(&parent) || !name_to_part.contains_key(&child) {
            continue;
        }
        if parent == child || parent_of.contains_key(&child) {
            continue;
        }
        // Reject cycles: walk ancestors from `parent` to verify `child` is not an ancestor.
        let mut anc = parent.as_str();
        let mut creates_cycle = false;
        while let Some(p) = parent_of.get(anc) {
            if p == &child {
                creates_cycle = true;
                break;
            }
            anc = p.as_str();
        }
        if creates_cycle {
            continue;
        }

        let fallback_jname = format!("{parent}_to_{child}");
        let base_jname = sanitize_urdf_name(if d.name.trim().is_empty() {
            &fallback_jname
        } else {
            &d.name
        });
        let mut jname = base_jname.clone();
        let mut suffix = 2usize;
        while !used_names.insert(jname.clone()) {
            jname = format!("{base_jname}_{suffix}_{idx}");
            suffix += 1;
        }

        let axis_raw = [
            f64::from(d.axis[0]),
            f64::from(d.axis[1]),
            f64::from(d.axis[2]),
        ];
        let axis_norm = (axis_raw[0] * axis_raw[0]
            + axis_raw[1] * axis_raw[1]
            + axis_raw[2] * axis_raw[2])
            .sqrt();
        let axis_xyz = if axis_norm > 1e-6 {
            [
                axis_raw[0] / axis_norm,
                axis_raw[1] / axis_norm,
                axis_raw[2] / axis_norm,
            ]
        } else {
            [0.0, 0.0, 1.0]
        };

        let world_origin_m = [
            f64::from(d.origin_mm[0]) * MM_TO_M,
            f64::from(d.origin_mm[1]) * MM_TO_M,
            f64::from(d.origin_mm[2]) * MM_TO_M,
        ];

        let lo_raw = f64::from(d.range_min.min(d.range_max));
        let hi_raw = f64::from(d.range_min.max(d.range_max));
        let has_span = (hi_raw - lo_raw).abs() > 1e-6;

        let (joint_type, limit) = match d.kind.trim().to_ascii_lowercase().as_str() {
            "revolute" | "hinge" => {
                if has_span {
                    (
                        UrdfJointType::Revolute,
                        Some(UrdfJointLimit {
                            lower: lo_raw.to_radians(),
                            upper: hi_raw.to_radians(),
                            effort: 5.0,
                            velocity: 6.0,
                        }),
                    )
                } else {
                    (UrdfJointType::Continuous, None)
                }
            }
            "continuous" => (UrdfJointType::Continuous, None),
            "prismatic" | "slider" => {
                let (lower, upper) = if has_span {
                    (lo_raw * MM_TO_M, hi_raw * MM_TO_M)
                } else {
                    (0.0, 0.05)
                };
                (
                    UrdfJointType::Prismatic,
                    Some(UrdfJointLimit {
                        lower,
                        upper,
                        effort: 20.0,
                        velocity: 0.5,
                    }),
                )
            }
            "helical" | "screw" => {
                // URDF has no native `helical` joint tag: represent bounded helical travel as a
                // multi-turn `revolute` joint (or `continuous` when unbounded) preserving exact axis & limits.
                if has_span {
                    (
                        UrdfJointType::Revolute,
                        Some(UrdfJointLimit {
                            lower: lo_raw.to_radians(),
                            upper: hi_raw.to_radians(),
                            effort: 8.0,
                            velocity: 10.0,
                        }),
                    )
                } else {
                    (UrdfJointType::Continuous, None)
                }
            }
            _ => (UrdfJointType::Fixed, None),
        };

        parent_of.insert(child.clone(), parent.clone());
        pending.push(PendingJoint {
            name: jname,
            joint_type,
            parent,
            child,
            world_origin_m,
            axis_xyz,
            limit,
        });
    }

    if pending.is_empty() {
        return Vec::new();
    }

    // Compute world frame of each parent in topological order from roots so child joints get exact
    // parent-local `origin_xyz_m` (because `export_urdf` accumulates `child_world = parent_world + origin_xyz_m`).
    let mut world_frame: HashMap<String, [f64; 3]> = HashMap::new();
    for lname in &link_names {
        if !parent_of.contains_key(lname) {
            world_frame.insert(lname.clone(), [0.0, 0.0, 0.0]);
        }
    }
    let mut progress = true;
    while progress {
        progress = false;
        for pj in &pending {
            if world_frame.contains_key(&pj.parent) && !world_frame.contains_key(&pj.child) {
                world_frame.insert(pj.child.clone(), pj.world_origin_m);
                progress = true;
            }
        }
    }

    pending
        .into_iter()
        .map(|pj| {
            let p_world = world_frame.get(&pj.parent).copied().unwrap_or([0.0; 3]);
            let local_origin = [
                pj.world_origin_m[0] - p_world[0],
                pj.world_origin_m[1] - p_world[1],
                pj.world_origin_m[2] - p_world[2],
            ];
            UrdfJointSpec {
                name: pj.name,
                joint_type: pj.joint_type,
                parent_link: pj.parent,
                child_link: pj.child,
                origin_xyz_m: local_origin,
                origin_rpy_rad: [0.0; 3],
                axis_xyz: pj.axis_xyz,
                limit: pj.limit,
            }
        })
        .collect()
}

/// Automatically derive a physically accurate, acyclic URDF kinematic tree for flagship
/// assemblies (`geared-latch`, `cable-clip`, `bearing-block`, `electronics-enclosure`,
/// `servo-bracket`) and arbitrary multi-part `.parts` assemblies.
pub fn infer_urdf_joints(model_name: &str, mesh: &SceneMesh) -> Vec<UrdfJointSpec> {
    if mesh.parts.len() <= 1 {
        return Vec::new();
    }

    let lower_model = format!(
        "{} {}",
        model_name.to_ascii_lowercase(),
        mesh.name.to_ascii_lowercase()
    );

    let link_names = assign_unique_link_names(&mesh.parts);
    let root_idx = pick_root_part_index(&mesh.parts, &lower_model);
    let root_name = link_names[root_idx].clone();

    let mut joints: Vec<UrdfJointSpec> = Vec::with_capacity(mesh.parts.len().saturating_sub(1));

    for (idx, part) in mesh.parts.iter().enumerate() {
        if idx == root_idx {
            continue;
        }
        let child_name = link_names[idx].clone();
        let pname = part.name.to_ascii_lowercase();
        let plabel = part.label.to_ascii_lowercase();
        let is_bought = matches!(part.kind, PartKind::Bought { .. });

        let spec = if lower_model.contains("geared") || lower_model.contains("latch") {
            if !is_bought
                && (pname.contains("knob") || pname.contains("pinion") || pname.contains("drive"))
            {
                let (orig, axis) = find_pivot_for_part(
                    mesh,
                    part,
                    &["knob.pivot_bore", "body.pivot_knob", "pin_knob.shaft"],
                    [0.0, 0.0, 1.0],
                );
                UrdfJointSpec {
                    name: format!("{root_name}_to_{child_name}_drive"),
                    joint_type: UrdfJointType::Continuous,
                    parent_link: root_name.clone(),
                    child_link: child_name,
                    origin_xyz_m: orig,
                    origin_rpy_rad: [0.0; 3],
                    axis_xyz: axis,
                    limit: None,
                }
            } else if !is_bought && pname.contains("cam") {
                let (orig, axis) = find_pivot_for_part(
                    mesh,
                    part,
                    &["cam.pivot_bore", "body.pivot_cam", "pin_cam.shaft"],
                    [0.0, 0.0, 1.0],
                );
                UrdfJointSpec {
                    name: format!("{root_name}_to_{child_name}_cam"),
                    joint_type: UrdfJointType::Revolute,
                    parent_link: root_name.clone(),
                    child_link: child_name,
                    origin_xyz_m: orig,
                    origin_rpy_rad: [0.0; 3],
                    axis_xyz: axis,
                    limit: Some(UrdfJointLimit {
                        lower: 0.0,
                        upper: 95.0_f64.to_radians(),
                        effort: 5.0,
                        velocity: 4.0,
                    }),
                }
            } else {
                fixed_joint(&root_name, &child_name, part)
            }
        } else if lower_model.contains("cable") || lower_model.contains("clip") {
            if !is_bought && (pname.contains("latch") || plabel.contains("latch")) {
                let (orig, axis) = find_pivot_for_part(
                    mesh,
                    part,
                    &["latch.pivot_bore", "clamp.hinge_bore", "pin_m3.shaft"],
                    [0.0, 1.0, 0.0],
                );
                UrdfJointSpec {
                    name: format!("{root_name}_to_{child_name}_hinge"),
                    joint_type: UrdfJointType::Revolute,
                    parent_link: root_name.clone(),
                    child_link: child_name,
                    origin_xyz_m: orig,
                    origin_rpy_rad: [0.0; 3],
                    axis_xyz: axis,
                    limit: Some(UrdfJointLimit {
                        lower: 0.0,
                        upper: 115.0_f64.to_radians(),
                        effort: 2.0,
                        velocity: 6.0,
                    }),
                }
            } else {
                fixed_joint(&root_name, &child_name, part)
            }
        } else if lower_model.contains("bearing") {
            if pname.contains("bearing") || plabel.contains("608") {
                let (orig, axis) = find_pivot_for_part(
                    mesh,
                    part,
                    &["housing.seat", "bearing.outer_race", "bearing.inner_race"],
                    [0.0, 1.0, 0.0],
                );
                UrdfJointSpec {
                    name: format!("{root_name}_to_{child_name}_spin"),
                    joint_type: UrdfJointType::Continuous,
                    parent_link: root_name.clone(),
                    child_link: child_name,
                    origin_xyz_m: orig,
                    origin_rpy_rad: [0.0; 3],
                    axis_xyz: axis,
                    limit: None,
                }
            } else {
                fixed_joint(&root_name, &child_name, part)
            }
        } else if lower_model.contains("enclosure") || lower_model.contains("esp32") {
            if !is_bought && (pname.contains("lid") || pname.contains("cover")) {
                let c = part.bounds.center();
                UrdfJointSpec {
                    name: format!("{root_name}_to_{child_name}_lift"),
                    joint_type: UrdfJointType::Prismatic,
                    parent_link: root_name.clone(),
                    child_link: child_name,
                    origin_xyz_m: [
                        f64::from(c.x) * MM_TO_M,
                        f64::from(c.y) * MM_TO_M,
                        f64::from(part.bounds.min.z) * MM_TO_M,
                    ],
                    origin_rpy_rad: [0.0; 3],
                    axis_xyz: [0.0, 0.0, 1.0],
                    limit: Some(UrdfJointLimit {
                        lower: 0.0,
                        upper: 0.04,
                        effort: 5.0,
                        velocity: 0.5,
                    }),
                }
            } else {
                fixed_joint(&root_name, &child_name, part)
            }
        } else if lower_model.contains("servo") || lower_model.contains("bracket") {
            if !is_bought
                && (pname.contains("horn")
                    || pname.contains("arm")
                    || pname.contains("link")
                    || pname.contains("gear")
                    || pname.contains("cam"))
            {
                let (orig, axis) = find_pivot_for_part(mesh, part, &[], [0.0, 0.0, 1.0]);
                UrdfJointSpec {
                    name: format!("{root_name}_to_{child_name}_servo"),
                    joint_type: UrdfJointType::Revolute,
                    parent_link: root_name.clone(),
                    child_link: child_name,
                    origin_xyz_m: orig,
                    origin_rpy_rad: [0.0; 3],
                    axis_xyz: axis,
                    limit: Some(UrdfJointLimit {
                        lower: -90.0_f64.to_radians(),
                        upper: 90.0_f64.to_radians(),
                        effort: 4.0,
                        velocity: 6.0,
                    }),
                }
            } else {
                fixed_joint(&root_name, &child_name, part)
            }
        } else if !is_bought
            && (pname.contains("gear")
                || pname.contains("wheel")
                || pname.contains("rotor")
                || pname.contains("knob"))
        {
            let (orig, axis) = find_pivot_for_part(mesh, part, &[], [0.0, 0.0, 1.0]);
            UrdfJointSpec {
                name: format!("{root_name}_to_{child_name}_rot"),
                joint_type: UrdfJointType::Continuous,
                parent_link: root_name.clone(),
                child_link: child_name,
                origin_xyz_m: orig,
                origin_rpy_rad: [0.0; 3],
                axis_xyz: axis,
                limit: None,
            }
        } else if !is_bought
            && (pname.contains("hinge")
                || pname.contains("latch")
                || pname.contains("arm")
                || pname.contains("lever")
                || pname.contains("cam"))
        {
            let (orig, axis) = find_pivot_for_part(mesh, part, &[], [0.0, 0.0, 1.0]);
            UrdfJointSpec {
                name: format!("{root_name}_to_{child_name}_hinge"),
                joint_type: UrdfJointType::Revolute,
                parent_link: root_name.clone(),
                child_link: child_name,
                origin_xyz_m: orig,
                origin_rpy_rad: [0.0; 3],
                axis_xyz: axis,
                limit: Some(UrdfJointLimit {
                    lower: -90.0_f64.to_radians(),
                    upper: 90.0_f64.to_radians(),
                    effort: 3.0,
                    velocity: 5.0,
                }),
            }
        } else {
            fixed_joint(&root_name, &child_name, part)
        };

        joints.push(spec);
    }

    joints
}

fn pick_root_part_index(parts: &[PartInstance], lower_model: &str) -> usize {
    let preferred = if lower_model.contains("geared") || lower_model.contains("latch") {
        &["latch_body", "body", "housing"][..]
    } else if lower_model.contains("cable") || lower_model.contains("clip") {
        &["clamp", "body", "base"][..]
    } else if lower_model.contains("enclosure") || lower_model.contains("esp32") {
        &["enclosure_body", "body", "base"][..]
    } else if lower_model.contains("bearing") {
        &["housing", "block", "base"][..]
    } else {
        &["base", "body", "housing", "frame", "bracket"][..]
    };

    for key in preferred {
        if let Some(i) = parts
            .iter()
            .position(|p| p.name.to_ascii_lowercase().contains(key))
        {
            return i;
        }
    }
    if let Some(i) = parts
        .iter()
        .position(|p| matches!(p.kind, PartKind::Printed) && p.explode_dir.len() < 1e-3)
    {
        return i;
    }
    if let Some(i) = parts
        .iter()
        .position(|p| matches!(p.kind, PartKind::Printed))
    {
        return i;
    }
    0
}

fn find_pivot_for_part(
    mesh: &SceneMesh,
    part: &PartInstance,
    face_hints: &[&str],
    default_axis: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    for hint in face_hints {
        if let Some(f) = mesh.faces.iter().find(|fm| fm.path == *hint)
            && let SurfaceKind::Cylinder { axis, .. } = f.kind
        {
            let norm_ax = normalize_vec3([
                f64::from(axis.x),
                f64::from(axis.y),
                f64::from(axis.z),
            ]);
            return (
                [
                    f64::from(f.centroid.x) * MM_TO_M,
                    f64::from(f.centroid.y) * MM_TO_M,
                    f64::from(f.centroid.z) * MM_TO_M,
                ],
                norm_ax,
            );
        }
    }
    // Fallback: look for any cylindrical bore on the part itself
    if let Some(f) = mesh.faces.iter().find(|fm| {
        fm.part_id == part.part_id && matches!(fm.kind, SurfaceKind::Cylinder { .. })
    }) && let SurfaceKind::Cylinder { axis, .. } = f.kind
    {
        let norm_ax = normalize_vec3([f64::from(axis.x), f64::from(axis.y), f64::from(axis.z)]);
        return (
            [
                f64::from(f.centroid.x) * MM_TO_M,
                f64::from(f.centroid.y) * MM_TO_M,
                f64::from(f.centroid.z) * MM_TO_M,
            ],
            norm_ax,
        );
    }

    let c = part.bounds.center();
    (
        [
            f64::from(c.x) * MM_TO_M,
            f64::from(c.y) * MM_TO_M,
            f64::from(c.z) * MM_TO_M,
        ],
        normalize_vec3(default_axis),
    )
}

fn fixed_joint(parent: &str, child: &str, part: &PartInstance) -> UrdfJointSpec {
    let c = part.bounds.center();
    UrdfJointSpec {
        name: format!("{parent}_to_{child}_fixed"),
        joint_type: UrdfJointType::Fixed,
        parent_link: parent.to_string(),
        child_link: child.to_string(),
        origin_xyz_m: [
            f64::from(c.x) * MM_TO_M,
            f64::from(c.y) * MM_TO_M,
            f64::from(c.z) * MM_TO_M,
        ],
        origin_rpy_rad: [0.0; 3],
        axis_xyz: [0.0, 0.0, 1.0],
        limit: None,
    }
}

// ============================================================================
// Pure-Rust URDF XML + Binary STL Bundle Exporter
// ============================================================================

/// Export a complete ROS / MuJoCo / Isaac Sim URDF package containing:
/// - Standards-compliant `<robot name="...">` XML with `<material>`, `<link>` (exact tetrahedral
///   `<inertial>`, `<visual>`, `<collision>`), and `<joint>` tree
/// - Link-local SI binary STL meshes (`meters`, aligned to each link's joint frame)
/// - Full structural & physical validation (`validate_urdf`)
pub fn export_urdf(
    doc_name: &str,
    mesh: &SceneMesh,
    joints: &[UrdfJointSpec],
    mesh_rel_dir: &str,
) -> UrdfPackage {
    let robot_name = sanitize_urdf_name(if doc_name.trim().is_empty() {
        &mesh.name
    } else {
        doc_name
    });
    let link_names = assign_unique_link_names(&mesh.parts);
    let name_to_part: HashMap<String, usize> = link_names
        .iter()
        .enumerate()
        .map(|(i, n)| (n.clone(), i))
        .collect();

    // Normalize joint link names and complete any unconnected parts with Fixed joints to root
    let mut active_joints: Vec<UrdfJointSpec> = joints
        .iter()
        .map(|j| {
            let mut jc = j.clone();
            jc.name = sanitize_urdf_name(&jc.name);
            jc.parent_link = resolve_link_name(&jc.parent_link, &name_to_part);
            jc.child_link = resolve_link_name(&jc.child_link, &name_to_part);
            jc
        })
        .collect();

    let children_set: HashSet<String> = active_joints
        .iter()
        .map(|j| j.child_link.clone())
        .collect();

    let root_link = link_names
        .iter()
        .find(|n| !children_set.contains(*n))
        .cloned()
        .unwrap_or_else(|| {
            link_names
                .first()
                .cloned()
                .unwrap_or_else(|| "base_link".into())
        });

    // Attach any remaining disconnected parts as Fixed links to root_link so URDF is always a single tree
    if link_names.len() > 1 {
        let mut connected: HashSet<String> = HashSet::new();
        connected.insert(root_link.clone());
        for j in &active_joints {
            connected.insert(j.child_link.clone());
        }
        for (idx, lname) in link_names.iter().enumerate() {
            if !connected.contains(lname) {
                active_joints.push(fixed_joint(&root_link, lname, &mesh.parts[idx]));
                connected.insert(lname.clone());
            }
        }
    }

    // Walk kinematic tree from root_link to determine each link's world frame origin (meters)
    let mut frame_world: HashMap<String, [f64; 3]> = HashMap::new();
    frame_world.insert(root_link.clone(), [0.0, 0.0, 0.0]);
    let mut queue: VecDeque<String> = VecDeque::new();
    queue.push_back(root_link.clone());
    while let Some(parent) = queue.pop_front() {
        let p_orig = frame_world[&parent];
        for j in &active_joints {
            if j.parent_link == parent && !frame_world.contains_key(&j.child_link) {
                let c_orig = [
                    p_orig[0] + j.origin_xyz_m[0],
                    p_orig[1] + j.origin_xyz_m[1],
                    p_orig[2] + j.origin_xyz_m[2],
                ];
                frame_world.insert(j.child_link.clone(), c_orig);
                queue.push_back(j.child_link.clone());
            }
        }
    }

    // Build per-link exact tetrahedral inertia + link-local SI binary STL payload
    let rel_prefix = mesh_rel_dir.trim_matches('/');
    let mut links: Vec<UrdfLinkMesh> = Vec::with_capacity(mesh.parts.len());

    if mesh.parts.is_empty() {
        let fallback = fallback_aabb_inertia(mesh, 0, 1270.0);
        let mesh_filename = if rel_prefix.is_empty() {
            format!("{root_link}.stl")
        } else {
            format!("{rel_prefix}/{root_link}.stl")
        };
        links.push(UrdfLinkMesh {
            link_name: root_link.clone(),
            part_id: 0,
            material_name: "mat_default".into(),
            color_rgba: [0.70, 0.72, 0.76, 1.0],
            mesh_filename,
            inertia: fallback,
            com_local_m: fallback.com_m,
            frame_world_m: [0.0; 3],
            stl_bytes: build_part_binary_stl_meters(mesh, None, [0.0; 3], &root_link),
        });
    } else {
        for (idx, part) in mesh.parts.iter().enumerate() {
            let link_name = link_names[idx].clone();
            let density = part_density_kg_m3(part);
            let inertia = compute_mesh_inertia_kg_m2(mesh, part.part_id, density);
            let f_orig = frame_world.get(&link_name).copied().unwrap_or([0.0; 3]);
            let com_local_m = [
                inertia.com_m[0] - f_orig[0],
                inertia.com_m[1] - f_orig[1],
                inertia.com_m[2] - f_orig[2],
            ];
            let mesh_filename = if rel_prefix.is_empty() {
                format!("{link_name}.stl")
            } else {
                format!("{rel_prefix}/{link_name}.stl")
            };
            let mat_name = format!("mat_{link_name}");
            let stl_bytes =
                build_part_binary_stl_meters(mesh, Some(part.part_id), f_orig, &link_name);

            links.push(UrdfLinkMesh {
                link_name,
                part_id: part.part_id,
                material_name: mat_name,
                color_rgba: [part.color[0], part.color[1], part.color[2], 1.0],
                mesh_filename,
                inertia,
                com_local_m,
                frame_world_m: f_orig,
                stl_bytes,
            });
        }
    }

    // Serialize standards-compliant URDF XML
    let mut xml = String::with_capacity(4096);
    xml.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    let _ = writeln!(xml, "<robot name=\"{}\">", xml_escape(&robot_name));

    // Materials
    for link in &links {
        let [r, g, b, a] = link.color_rgba;
        let _ = writeln!(
            xml,
            "  <material name=\"{}\">\n    <color rgba=\"{r:.4} {g:.4} {b:.4} {a:.4}\"/>\n  </material>",
            xml_escape(&link.material_name)
        );
    }

    // Links
    for link in &links {
        let inr = link.inertia;
        let [cx, cy, cz] = link.com_local_m;
        let _ = writeln!(xml, "  <link name=\"{}\">", xml_escape(&link.link_name));
        let _ = writeln!(xml, "    <inertial>");
        let _ = writeln!(
            xml,
            "      <origin xyz=\"{cx:.6} {cy:.6} {cz:.6}\" rpy=\"0 0 0\"/>"
        );
        let _ = writeln!(xml, "      <mass value=\"{:.8}\"/>", inr.mass_kg);
        let _ = writeln!(
            xml,
            "      <inertia ixx=\"{:.10}\" ixy=\"{:.10}\" ixz=\"{:.10}\" iyy=\"{:.10}\" iyz=\"{:.10}\" izz=\"{:.10}\"/>",
            inr.ixx, inr.ixy, inr.ixz, inr.iyy, inr.iyz, inr.izz
        );
        let _ = writeln!(xml, "    </inertial>");

        let _ = writeln!(xml, "    <visual>");
        let _ = writeln!(xml, "      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>");
        let _ = writeln!(xml, "      <geometry>");
        let _ = writeln!(
            xml,
            "        <mesh filename=\"{}\" scale=\"1 1 1\"/>",
            xml_escape(&link.mesh_filename)
        );
        let _ = writeln!(xml, "      </geometry>");
        let _ = writeln!(
            xml,
            "      <material name=\"{}\"/>",
            xml_escape(&link.material_name)
        );
        let _ = writeln!(xml, "    </visual>");

        let _ = writeln!(xml, "    <collision>");
        let _ = writeln!(xml, "      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>");
        let _ = writeln!(xml, "      <geometry>");
        let _ = writeln!(
            xml,
            "        <mesh filename=\"{}\" scale=\"1 1 1\"/>",
            xml_escape(&link.mesh_filename)
        );
        let _ = writeln!(xml, "      </geometry>");
        let _ = writeln!(xml, "    </collision>");
        let _ = writeln!(xml, "  </link>");
    }

    // Joints
    for j in &active_joints {
        let _ = writeln!(
            xml,
            "  <joint name=\"{}\" type=\"{}\">",
            xml_escape(&j.name),
            j.joint_type.as_str()
        );
        let _ = writeln!(
            xml,
            "    <parent link=\"{}\"/>",
            xml_escape(&j.parent_link)
        );
        let _ = writeln!(xml, "    <child link=\"{}\"/>", xml_escape(&j.child_link));
        let _ = writeln!(
            xml,
            "    <origin xyz=\"{:.6} {:.6} {:.6}\" rpy=\"{:.6} {:.6} {:.6}\"/>",
            j.origin_xyz_m[0],
            j.origin_xyz_m[1],
            j.origin_xyz_m[2],
            j.origin_rpy_rad[0],
            j.origin_rpy_rad[1],
            j.origin_rpy_rad[2]
        );
        if j.joint_type != UrdfJointType::Fixed {
            let ax = normalize_vec3(j.axis_xyz);
            let _ = writeln!(
                xml,
                "    <axis xyz=\"{:.6} {:.6} {:.6}\"/>",
                ax[0], ax[1], ax[2]
            );
        }
        if let Some(lim) = j.limit {
            let _ = writeln!(
                xml,
                "    <limit lower=\"{:.6}\" upper=\"{:.6}\" effort=\"{:.4}\" velocity=\"{:.4}\"/>",
                lim.lower, lim.upper, lim.effort, lim.velocity
            );
        }
        let _ = writeln!(xml, "  </joint>");
    }

    xml.push_str("</robot>\n");

    let validation = validate_urdf(&xml).unwrap_or_else(|_| UrdfValidationReport {
        robot_name: robot_name.clone(),
        root_link: root_link.clone(),
        link_count: links.len(),
        joint_count: active_joints.len(),
        total_mass_kg: links.iter().map(|l| l.inertia.mass_kg).sum(),
        revolute_joints: active_joints
            .iter()
            .filter(|j| j.joint_type == UrdfJointType::Revolute)
            .count(),
        continuous_joints: active_joints
            .iter()
            .filter(|j| j.joint_type == UrdfJointType::Continuous)
            .count(),
        prismatic_joints: active_joints
            .iter()
            .filter(|j| j.joint_type == UrdfJointType::Prismatic)
            .count(),
        fixed_joints: active_joints
            .iter()
            .filter(|j| j.joint_type == UrdfJointType::Fixed)
            .count(),
    });

    UrdfPackage {
        robot_name,
        urdf_xml: xml,
        root_link,
        links,
        joints: active_joints,
        validation,
    }
}

/// Write a complete URDF robotics bundle to `out_dir`:
/// - `out_dir/<robot>.urdf`
/// - `out_dir/meshes/<link>.stl` (per-link binary STL in meters, aligned to link-local frame)
/// - `out_dir/meshes/<robot>.3mf` (full assembly 3MF mesh archive)
pub fn write_urdf_bundle(
    out_dir: &Path,
    doc_name: &str,
    mesh: &SceneMesh,
    joints: &[UrdfJointSpec],
) -> Result<UrdfBundleReport, String> {
    let pkg = export_urdf(doc_name, mesh, joints, "meshes");
    let validation = validate_urdf(&pkg.urdf_xml)?;

    let meshes_dir = out_dir.join("meshes");
    fs::create_dir_all(&meshes_dir)
        .map_err(|e| format!("failed to create URDF meshes dir '{}': {e}", meshes_dir.display()))?;

    let urdf_path = out_dir.join(format!("{}.urdf", pkg.robot_name));
    fs::write(&urdf_path, pkg.urdf_xml.as_bytes())
        .map_err(|e| format!("failed to write URDF '{}': {e}", urdf_path.display()))?;

    let mut mesh_stl_paths = Vec::with_capacity(pkg.links.len());
    for link in &pkg.links {
        let stl_path = out_dir.join(&link.mesh_filename);
        if let Some(parent) = stl_path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create link mesh dir: {e}"))?;
        }
        fs::write(&stl_path, &link.stl_bytes)
            .map_err(|e| format!("failed to write STL '{}': {e}", stl_path.display()))?;
        mesh_stl_paths.push(stl_path);
    }

    let assembly_3mf_path = meshes_dir.join(format!("{}.3mf", pkg.robot_name));
    parts_geom::export_3mf(mesh, &assembly_3mf_path)?;

    Ok(UrdfBundleReport {
        urdf_path,
        mesh_stl_paths,
        assembly_3mf_path,
        validation,
    })
}

/// Write a single part's triangles to a valid binary STL payload in meters, shifted into link-local frame.
fn build_part_binary_stl_meters(
    mesh: &SceneMesh,
    part_id: Option<u32>,
    frame_origin_m: [f64; 3],
    link_name: &str,
) -> Vec<u8> {
    let mut tris: Vec<[[f32; 3]; 3]> = Vec::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if let Some(pid) = part_id
            && v0.part_id != pid
        {
            continue;
        }
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let to_local = |p: [f32; 3]| -> [f32; 3] {
            [
                (f64::from(p[0]) * MM_TO_M - frame_origin_m[0]) as f32,
                (f64::from(p[1]) * MM_TO_M - frame_origin_m[1]) as f32,
                (f64::from(p[2]) * MM_TO_M - frame_origin_m[2]) as f32,
            ]
        };
        tris.push([to_local(v0.pos), to_local(v1.pos), to_local(v2.pos)]);
    }

    let tri_count = tris.len() as u32;
    let mut buf = Vec::with_capacity(84 + tris.len() * 50);
    let mut header = [0u8; 80];
    let label = format!("parts URDF binary STL (m): {link_name}");
    let bytes = label.as_bytes();
    let copy_n = bytes.len().min(80);
    header[..copy_n].copy_from_slice(&bytes[..copy_n]);
    buf.extend_from_slice(&header);
    buf.extend_from_slice(&tri_count.to_le_bytes());

    for [p0, p1, p2] in tris {
        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
        let nx = e1[1] * e2[2] - e1[2] * e2[1];
        let ny = e1[2] * e2[0] - e1[0] * e2[2];
        let nz = e1[0] * e2[1] - e1[1] * e2[0];
        let nlen = (nx * nx + ny * ny + nz * nz).sqrt();
        let n = if nlen > 1e-12 {
            [nx / nlen, ny / nlen, nz / nlen]
        } else {
            [0.0, 0.0, 1.0]
        };
        for val in [
            n[0], n[1], n[2], p0[0], p0[1], p0[2], p1[0], p1[1], p1[2], p2[0], p2[1], p2[2],
        ] {
            buf.extend_from_slice(&val.to_le_bytes());
        }
        buf.extend_from_slice(&0u16.to_le_bytes());
    }
    buf
}

// ============================================================================
// Strict Clean-Room URDF XML & Physics Validator (`validate_urdf`)
// ============================================================================

#[derive(Default)]
struct ParsedLink {
    name: String,
    mass: Option<f64>,
    inertia: Option<[f64; 6]>, // [ixx, ixy, ixz, iyy, iyz, izz]
}

#[derive(Default)]
struct ParsedJoint {
    name: String,
    jtype: String,
    parent: Option<String>,
    child: Option<String>,
    axis: Option<[f64; 3]>,
    limit: Option<(f64, f64, f64, f64)>, // (lower, upper, effort, velocity)
}

/// Strictly validate a URDF XML document:
/// - Balanced XML tag nesting and well-formed attributes
/// - Unique `<robot>` root with non-empty `name`
/// - Every `<link>` has positive mass and a strictly positive-definite 3x3 inertia tensor
///   satisfying triangle inequalities (`ixx + iyy >= izz - eps`, etc.) and Sylvester's criterion
/// - Every `<joint>` connects existing parent/child links, satisfies tree uniqueness (single root),
///   acyclicity (DAG covering every link), valid axis norm, and valid `<limit>` bounds
pub fn validate_urdf(xml: &str) -> Result<UrdfValidationReport, String> {
    let bytes = xml.as_bytes();
    let len = bytes.len();
    let mut pos = 0usize;
    let mut stack: Vec<String> = Vec::new();

    let mut robot_name: Option<String> = None;
    let mut links: Vec<ParsedLink> = Vec::new();
    let mut link_names: HashSet<String> = HashSet::new();
    let mut joints: Vec<ParsedJoint> = Vec::new();
    let mut joint_names: HashSet<String> = HashSet::new();

    let mut cur_link: Option<ParsedLink> = None;
    let mut cur_joint: Option<ParsedJoint> = None;

    while pos < len {
        let Some(lt_rel) = xml[pos..].find('<') else {
            break;
        };
        pos += lt_rel;

        if xml[pos..].starts_with("<!--") {
            let Some(end_rel) = xml[pos + 4..].find("-->") else {
                return Err("unclosed XML comment `<!--`".into());
            };
            pos += 4 + end_rel + 3;
            continue;
        }
        if xml[pos..].starts_with("<?") {
            let Some(end_rel) = xml[pos + 2..].find("?>") else {
                return Err("unclosed XML processing instruction `<?`".into());
            };
            pos += 2 + end_rel + 2;
            continue;
        }

        let Some(gt_rel) = find_tag_end(&xml[pos..]) else {
            return Err(format!("unclosed XML tag starting at byte {pos}"));
        };
        let raw_tag = &xml[pos + 1..pos + gt_rel];
        pos += gt_rel + 1;

        let trimmed = raw_tag.trim();
        if trimmed.is_empty() {
            return Err("empty XML tag `<>`".into());
        }

        if let Some(close_name_raw) = trimmed.strip_prefix('/') {
            let close_name = close_name_raw.trim();
            let Some(expected) = stack.pop() else {
                return Err(format!("unexpected closing tag `</{close_name}>` with empty stack"));
            };
            if expected != close_name {
                return Err(format!(
                    "mismatched XML closing tag `</{close_name}>`, expected `</{expected}>`"
                ));
            }
            if close_name == "link"
                && let Some(lk) = cur_link.take()
            {
                links.push(lk);
            } else if close_name == "joint"
                && let Some(jt) = cur_joint.take()
            {
                joints.push(jt);
            }
            continue;
        }

        let self_closing = trimmed.ends_with('/');
        let inner = if self_closing {
            trimmed[..trimmed.len() - 1].trim()
        } else {
            trimmed
        };
        let (tag_name, attr_str) = split_tag_name(inner);
        if tag_name.is_empty() {
            return Err("XML tag missing element name".into());
        }
        let attrs = parse_xml_attrs(attr_str)?;

        if !self_closing {
            stack.push(tag_name.to_string());
        }

        match tag_name {
            "robot" => {
                let rname = attrs
                    .get("name")
                    .cloned()
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| "<robot> missing non-empty `name` attribute".to_string())?;
                if robot_name.is_some() {
                    return Err("multiple <robot> root elements found".into());
                }
                robot_name = Some(rname);
            }
            "link" => {
                let lname = attrs
                    .get("name")
                    .cloned()
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| "<link> missing non-empty `name` attribute".to_string())?;
                if !link_names.insert(lname.clone()) {
                    return Err(format!("duplicate <link name=\"{lname}\">"));
                }
                let lk = ParsedLink {
                    name: lname,
                    ..Default::default()
                };
                if self_closing {
                    links.push(lk);
                } else {
                    cur_link = Some(lk);
                }
            }
            "mass" => {
                if let Some(lk) = cur_link.as_mut() {
                    let val_s = attrs
                        .get("value")
                        .ok_or_else(|| format!("link `{}` <mass> missing `value`", lk.name))?;
                    let m = val_s.parse::<f64>().map_err(|_| {
                        format!("link `{}` invalid <mass value=\"{val_s}\">", lk.name)
                    })?;
                    lk.mass = Some(m);
                }
            }
            "inertia" => {
                if let Some(lk) = cur_link.as_mut() {
                    let get_f = |k: &str| -> Result<f64, String> {
                        let vs = attrs.get(k).ok_or_else(|| {
                            format!("link `{}` <inertia> missing `{k}`", lk.name)
                        })?;
                        vs.parse::<f64>().map_err(|_| {
                            format!("link `{}` invalid inertia `{k}=\"{vs}\"`", lk.name)
                        })
                    };
                    lk.inertia = Some([
                        get_f("ixx")?,
                        get_f("ixy")?,
                        get_f("ixz")?,
                        get_f("iyy")?,
                        get_f("iyz")?,
                        get_f("izz")?,
                    ]);
                }
            }
            "joint" => {
                let jname = attrs
                    .get("name")
                    .cloned()
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| "<joint> missing non-empty `name` attribute".to_string())?;
                let jtype = attrs
                    .get("type")
                    .cloned()
                    .ok_or_else(|| format!("joint `{jname}` missing `type` attribute"))?;
                if !matches!(
                    jtype.as_str(),
                    "revolute" | "prismatic" | "continuous" | "fixed" | "floating" | "planar"
                ) {
                    return Err(format!("joint `{jname}` has unsupported type `{jtype}`"));
                }
                if !joint_names.insert(jname.clone()) {
                    return Err(format!("duplicate <joint name=\"{jname}\">"));
                }
                let jt = ParsedJoint {
                    name: jname,
                    jtype,
                    ..Default::default()
                };
                if self_closing {
                    joints.push(jt);
                } else {
                    cur_joint = Some(jt);
                }
            }
            "parent" => {
                if let Some(jt) = cur_joint.as_mut() {
                    let pl = attrs
                        .get("link")
                        .cloned()
                        .filter(|s| !s.is_empty())
                        .ok_or_else(|| format!("joint `{}` <parent> missing `link`", jt.name))?;
                    jt.parent = Some(pl);
                }
            }
            "child" => {
                if let Some(jt) = cur_joint.as_mut() {
                    let cl = attrs
                        .get("link")
                        .cloned()
                        .filter(|s| !s.is_empty())
                        .ok_or_else(|| format!("joint `{}` <child> missing `link`", jt.name))?;
                    jt.child = Some(cl);
                }
            }
            "axis" => {
                if let Some(jt) = cur_joint.as_mut() {
                    let xyz_s = attrs
                        .get("xyz")
                        .ok_or_else(|| format!("joint `{}` <axis> missing `xyz`", jt.name))?;
                    let v = parse_vec3_attr(xyz_s).ok_or_else(|| {
                        format!("joint `{}` invalid <axis xyz=\"{xyz_s}\">", jt.name)
                    })?;
                    jt.axis = Some(v);
                }
            }
            "limit" => {
                if let Some(jt) = cur_joint.as_mut() {
                    let parse_attr = |k: &str, default: Option<f64>| -> Result<f64, String> {
                        match attrs.get(k) {
                            Some(vs) => vs.parse::<f64>().map_err(|_| {
                                format!("joint `{}` invalid limit `{k}=\"{vs}\"`", jt.name)
                            }),
                            None => default.ok_or_else(|| {
                                format!("joint `{}` <limit> missing `{k}`", jt.name)
                            }),
                        }
                    };
                    let lower = parse_attr("lower", Some(0.0))?;
                    let upper = parse_attr("upper", Some(0.0))?;
                    let effort = parse_attr("effort", None)?;
                    let velocity = parse_attr("velocity", None)?;
                    jt.limit = Some((lower, upper, effort, velocity));
                }
            }
            _ => {}
        }
    }

    if !stack.is_empty() {
        return Err(format!("unclosed XML tag(s): {}", stack.join(", ")));
    }
    let robot_name = robot_name.ok_or_else(|| "URDF missing <robot> root element".to_string())?;
    if links.is_empty() {
        return Err("URDF contains zero <link> elements".into());
    }

    // Validate positive mass & positive-definite inertia tensor for every link
    let mut total_mass_kg = 0.0_f64;
    for lk in &links {
        let mass = lk
            .mass
            .ok_or_else(|| format!("link `{}` missing <inertial><mass>", lk.name))?;
        if !mass.is_finite() || mass <= 0.0 {
            return Err(format!(
                "link `{}` has non-positive mass {mass} kg",
                lk.name
            ));
        }
        total_mass_kg += mass;

        let [ixx, ixy, ixz, iyy, iyz, izz] = lk
            .inertia
            .ok_or_else(|| format!("link `{}` missing <inertial><inertia>", lk.name))?;
        check_inertia_positive_definite(ixx, iyy, izz, ixy, ixz, iyz)
            .map_err(|e| format!("link `{}` invalid inertia tensor: {e}", lk.name))?;
    }

    // Validate joints, tree parent uniqueness, single root, acyclicity, and limits
    let mut in_degree: HashMap<&str, usize> = links.iter().map(|l| (l.name.as_str(), 0)).collect();
    let mut adj: HashMap<&str, Vec<&str>> = HashMap::new();

    let mut revolute_joints = 0usize;
    let mut continuous_joints = 0usize;
    let mut prismatic_joints = 0usize;
    let mut fixed_joints = 0usize;

    for jt in &joints {
        let parent = jt
            .parent
            .as_deref()
            .ok_or_else(|| format!("joint `{}` missing <parent>", jt.name))?;
        let child = jt
            .child
            .as_deref()
            .ok_or_else(|| format!("joint `{}` missing <child>", jt.name))?;
        if !link_names.contains(parent) {
            return Err(format!(
                "joint `{}` references unknown parent link `{parent}`",
                jt.name
            ));
        }
        if !link_names.contains(child) {
            return Err(format!(
                "joint `{}` references unknown child link `{child}`",
                jt.name
            ));
        }
        if parent == child {
            return Err(format!(
                "joint `{}` forms a self-loop on link `{parent}`",
                jt.name
            ));
        }

        let deg = in_degree.get_mut(child).unwrap();
        *deg += 1;
        if *deg > 1 {
            return Err(format!(
                "link `{child}` has multiple parent joints (URDF must be a tree)"
            ));
        }
        adj.entry(parent).or_default().push(child);

        match jt.jtype.as_str() {
            "revolute" => {
                revolute_joints += 1;
                validate_joint_axis_and_limits(jt, true)?;
            }
            "prismatic" => {
                prismatic_joints += 1;
                validate_joint_axis_and_limits(jt, true)?;
            }
            "continuous" => {
                continuous_joints += 1;
                validate_joint_axis_and_limits(jt, false)?;
            }
            "fixed" => {
                fixed_joints += 1;
            }
            _ => {}
        }
    }

    let roots: Vec<&str> = in_degree
        .iter()
        .filter(|&(_, &deg)| deg == 0)
        .map(|(&name, _)| name)
        .collect();
    if roots.len() != 1 {
        return Err(format!(
            "URDF must have exactly 1 root link, found {} ({:?})",
            roots.len(),
            roots
        ));
    }
    let root_link = roots[0].to_string();

    // BFS from unique root verifies acyclicity & full connectivity across all links
    let mut visited: HashSet<&str> = HashSet::new();
    let mut q: VecDeque<&str> = VecDeque::new();
    visited.insert(root_link.as_str());
    q.push_back(root_link.as_str());
    while let Some(u) = q.pop_front() {
        if let Some(children) = adj.get(u) {
            for &v in children {
                if !visited.insert(v) {
                    return Err(format!("cycle detected in URDF kinematic graph at `{v}`"));
                }
                q.push_back(v);
            }
        }
    }
    if visited.len() != links.len() {
        return Err(format!(
            "URDF kinematic tree is disconnected or cyclic: visited {} of {} links from root `{root_link}`",
            visited.len(),
            links.len()
        ));
    }

    Ok(UrdfValidationReport {
        robot_name,
        root_link,
        link_count: links.len(),
        joint_count: joints.len(),
        total_mass_kg,
        revolute_joints,
        continuous_joints,
        prismatic_joints,
        fixed_joints,
    })
}

fn check_inertia_positive_definite(
    ixx: f64,
    iyy: f64,
    izz: f64,
    ixy: f64,
    ixz: f64,
    iyz: f64,
) -> Result<(), String> {
    for (label, v) in [
        ("ixx", ixx),
        ("iyy", iyy),
        ("izz", izz),
        ("ixy", ixy),
        ("ixz", ixz),
        ("iyz", iyz),
    ] {
        if !v.is_finite() {
            return Err(format!("{label} is non-finite ({v})"));
        }
    }
    if ixx <= 0.0 || iyy <= 0.0 || izz <= 0.0 {
        return Err(format!(
            "diagonal entries must be strictly positive (ixx={ixx}, iyy={iyy}, izz={izz})"
        ));
    }
    let eps = 1e-9 * (ixx + iyy + izz).max(1.0);
    if ixx + iyy < izz - eps || iyy + izz < ixx - eps || izz + ixx < iyy - eps {
        return Err(format!(
            "triangle inequality violated (ixx={ixx:.3e}, iyy={iyy:.3e}, izz={izz:.3e})"
        ));
    }
    let det2 = ixx * iyy - ixy * ixy;
    if det2 <= 0.0 {
        return Err(format!("2x2 leading principal minor <= 0 ({det2:.3e})"));
    }
    let det3 = ixx * (iyy * izz - iyz * iyz)
        - ixy * (ixy * izz - iyz * ixz)
        + ixz * (ixy * iyz - iyy * ixz);
    if det3 <= 0.0 {
        return Err(format!(
            "3x3 inertia determinant <= 0 ({det3:.3e}) — not positive definite"
        ));
    }
    Ok(())
}

fn validate_joint_axis_and_limits(jt: &ParsedJoint, require_limit: bool) -> Result<(), String> {
    if let Some(ax) = jt.axis {
        let norm = (ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]).sqrt();
        if !norm.is_finite() || norm < 1e-6 {
            return Err(format!("joint `{}` has zero-length axis", jt.name));
        }
    }
    if require_limit {
        let (lower, upper, effort, velocity) = jt.limit.ok_or_else(|| {
            format!("{} joint `{}` requires <limit>", jt.jtype, jt.name)
        })?;
        if !lower.is_finite()
            || !upper.is_finite()
            || !effort.is_finite()
            || !velocity.is_finite()
        {
            return Err(format!("joint `{}` has non-finite limit values", jt.name));
        }
        if lower > upper {
            return Err(format!(
                "joint `{}` has inverted limits lower={lower} > upper={upper}",
                jt.name
            ));
        }
        if effort <= 0.0 || velocity <= 0.0 {
            return Err(format!(
                "joint `{}` limit requires positive effort ({effort}) and velocity ({velocity})",
                jt.name
            ));
        }
    }
    Ok(())
}

// ============================================================================
// XML & Naming Helpers
// ============================================================================

fn assign_unique_link_names(parts: &[PartInstance]) -> Vec<String> {
    let mut used: HashSet<String> = HashSet::new();
    let mut out = Vec::with_capacity(parts.len());
    for (idx, part) in parts.iter().enumerate() {
        let base = sanitize_urdf_name(if part.name.trim().is_empty() {
            &part.label
        } else {
            &part.name
        });
        let mut candidate = if base.is_empty() {
            format!("link_{idx}")
        } else {
            base.clone()
        };
        let mut suffix = 2usize;
        while !used.insert(candidate.clone()) {
            candidate = format!("{base}_{suffix}");
            suffix += 1;
        }
        out.push(candidate);
    }
    out
}

fn resolve_link_name(raw: &str, name_to_part: &HashMap<String, usize>) -> String {
    let clean = sanitize_urdf_name(raw);
    if name_to_part.contains_key(&clean) {
        return clean;
    }
    if name_to_part.contains_key(raw) {
        return raw.to_string();
    }
    clean
}

fn sanitize_urdf_name(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    let mut prev_us = false;
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_us = false;
        } else if (ch == '_' || ch == '-' || ch == ' ' || ch == '.' || ch == '/') && !prev_us {
            out.push('_');
            prev_us = true;
        }
    }
    let trimmed = out.trim_matches('_').to_string();
    if trimmed.is_empty() {
        "robot".into()
    } else if trimmed.as_bytes()[0].is_ascii_digit() {
        format!("p_{trimmed}")
    } else {
        trimmed
    }
}

fn normalize_vec3(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l > 1e-9 && l.is_finite() {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [0.0, 0.0, 1.0]
    }
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

fn find_tag_end(s: &str) -> Option<usize> {
    let mut in_quote: Option<u8> = None;
    for (idx, &b) in s.as_bytes().iter().enumerate() {
        match in_quote {
            Some(q) if b == q => in_quote = None,
            Some(_) => {}
            None if b == b'"' || b == b'\'' => in_quote = Some(b),
            None if b == b'>' => return Some(idx),
            _ => {}
        }
    }
    None
}

fn split_tag_name(inner: &str) -> (&str, &str) {
    match inner.find(|c: char| c.is_ascii_whitespace()) {
        Some(i) => (&inner[..i], inner[i..].trim()),
        None => (inner, ""),
    }
}

fn parse_xml_attrs(s: &str) -> Result<HashMap<String, String>, String> {
    let mut map = HashMap::new();
    let bytes = s.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;

    while i < len {
        while i < len && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= len {
            break;
        }
        let key_start = i;
        while i < len && bytes[i] != b'=' && !bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        let key = s[key_start..i].to_string();
        while i < len && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= len || bytes[i] != b'=' {
            return Err(format!("malformed XML attribute `{key}` missing `=`"));
        }
        i += 1;
        while i < len && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= len || (bytes[i] != b'"' && bytes[i] != b'\'') {
            return Err(format!("XML attribute `{key}` missing opening quote"));
        }
        let quote = bytes[i];
        i += 1;
        let val_start = i;
        while i < len && bytes[i] != quote {
            i += 1;
        }
        if i >= len {
            return Err(format!("XML attribute `{key}` missing closing quote"));
        }
        let val = s[val_start..i].to_string();
        i += 1;
        map.insert(key, val);
    }

    Ok(map)
}

fn parse_vec3_attr(s: &str) -> Option<[f64; 3]> {
    let vals: Vec<f64> = s
        .split_whitespace()
        .filter_map(|t| t.parse::<f64>().ok())
        .collect();
    if vals.len() == 3 {
        Some([vals[0], vals[1], vals[2]])
    } else {
        None
    }
}

#[cfg(test)]
mod decl_tests {
    use super::*;
    use std::collections::BTreeMap;

    #[test]
    fn urdf_joints_from_decls_exports_valid_xml_for_all_joint_kinds() {
        let src = r#"parts 1
name = "Declarative Kinematics"
part base  { box(40 mm, 30 mm, 12 mm) }
part lid   { box(40 mm, 30 mm, 4 mm) }
part slide { box(12 mm, 16 mm, 8 mm) |> translate(35 mm, 0 mm, 0 mm) }
part screw { cylinder(8 mm, 14 mm) |> translate(0 mm, 0 mm, 20 mm) }
part cap   { box(12 mm, 12 mm, 3 mm) |> translate(0 mm, 0 mm, 36 mm) }

assembly {
    mate lid.bottom to base.top gap: 0.2 mm
    joint hinge  = revolute(base, lid, axis: x, origin: (0 mm, 15 mm, 12 mm), range: 0 deg..110 deg)
    joint slider = prismatic(base, slide, axis: y, origin: (20 mm, 0 mm, 4 mm), range: 0 mm..25 mm)
    joint lead   = helical(lid, screw, axis: z, origin: (0 mm, 0 mm, 16 mm), range: 0 deg..720 deg)
    joint lock   = fixed(screw, cap)
}
"#;
        let doc = parts_lang::parse_parts(src, None).expect("parse kinematics");
        assert_eq!(doc.joints.len(), 4);
        let mesh = parts_lang::build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build");

        let specs = urdf_joints_from_decls(&doc.joints, &mesh);
        assert_eq!(specs.len(), 4);
        assert_eq!(specs[0].name, "hinge");
        assert_eq!(specs[0].joint_type, UrdfJointType::Revolute);
        assert_eq!(specs[1].name, "slider");
        assert_eq!(specs[1].joint_type, UrdfJointType::Prismatic);
        assert_eq!(specs[2].name, "lead");
        assert_eq!(specs[2].joint_type, UrdfJointType::Revolute);
        assert_eq!(specs[3].name, "lock");
        assert_eq!(specs[3].joint_type, UrdfJointType::Fixed);

        let pkg = export_urdf("decl_kin", &mesh, &specs, "meshes");
        let val = validate_urdf(&pkg.urdf_xml).expect("URDF from decls must validate 100%");
        assert_eq!(val.link_count, 5);
        assert_eq!(val.joint_count, 4);
        assert_eq!(val.revolute_joints, 2); // hinge + helical lead
        assert_eq!(val.prismatic_joints, 1); // slider
        assert_eq!(val.fixed_joints, 1); // lock
        assert!(pkg.urdf_xml.contains("<joint name=\"hinge\" type=\"revolute\">"));
        assert!(pkg.urdf_xml.contains("<joint name=\"slider\" type=\"prismatic\">"));
        assert!(pkg.urdf_xml.contains("<joint name=\"lead\" type=\"revolute\">"));
        assert!(pkg.urdf_xml.contains("<joint name=\"lock\" type=\"fixed\">"));
    }
}
