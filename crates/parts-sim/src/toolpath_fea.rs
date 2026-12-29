#![forbid(unsafe_code)]

//! Toolpath-exact anisotropic H8 FEA, print thermal warpage with inverse pre-warp
//! compensation, and thermal softening (`Tg`), Findley/Norton creep, and Basquin S-N
//! cyclic fatigue evaluation (`GIN-5846`).

use crate::fea::{
    FilamentKind, FilamentProps, PrintOrientation, h8_element_stiffness, is_stiffness_spd,
};
use parts_geom::{Aabb, MeshBvh, PartKind, SceneMesh, StressField, StressZone, Vec3};
use parts_lang::{ModelKind, PartDoc};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};
use std::f64::consts::PI;

// ============================================================================
// 1. Toolpath-Exact Anisotropic H8 FEA
// ============================================================================

/// Print road / feature classification mapped onto each H8 voxel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RoadVoxelKind {
    OuterPerimeter,
    InnerPerimeter,
    Infill,
    Bridge,
    Seam,
    ScarfSeam,
    SolidMetal,
}

impl RoadVoxelKind {
    /// Local stiffness multiplier relative to solid perimeter filament properties.
    pub fn modulus_factor(self, infill_density: f32) -> f64 {
        match self {
            Self::OuterPerimeter | Self::SolidMetal => 1.00,
            Self::InnerPerimeter => 0.98,
            Self::Infill => f64::from(infill_density.clamp(0.10, 1.0))
                .powf(1.65)
                .max(0.03),
            Self::Bridge => 0.72,
            // Micro-notch/weld at seam retains near-bulk elastic stiffness while sharply reducing weld strength
            Self::Seam => 0.96,
            Self::ScarfSeam => 0.99,
        }
    }

    /// Local in-plane / tangential strength knockdown factor.
    pub fn strength_factor(self, infill_density: f32) -> f64 {
        match self {
            Self::OuterPerimeter | Self::SolidMetal => 1.00,
            Self::InnerPerimeter => 0.97,
            // Ashby cellular plastic collapse scales as rho^1.5 while stiffness scales as rho^1.65
            Self::Infill => f64::from(infill_density.clamp(0.10, 1.0))
                .powf(1.50)
                .max(0.04),
            Self::Bridge => 0.68,
            Self::Seam => 0.58,
            Self::ScarfSeam => 0.86,
        }
    }

    /// Local interlayer Z-strength knockdown factor.
    pub fn interlayer_strength_factor(self, infill_density: f32) -> f64 {
        match self {
            Self::OuterPerimeter | Self::SolidMetal => 1.00,
            Self::InnerPerimeter => 0.97,
            Self::Infill => f64::from(infill_density.clamp(0.10, 1.0))
                .powf(1.50)
                .max(0.04),
            Self::Bridge => 0.68,
            Self::Seam => 0.78,
            Self::ScarfSeam => 0.92,
        }
    }

    pub const fn is_seam(self) -> bool {
        matches!(self, Self::Seam | Self::ScarfSeam)
    }
}

/// Single deposited road sample from `parts-fab` or synthesized directly from a `SceneMesh`.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ToolpathRoadSample {
    pub center: [f32; 3],
    pub tangent_xy: [f32; 2],
    pub kind: RoadVoxelKind,
    pub infill_density: f32,
    pub layer_z: f32,
}

/// Full 3D toolpath deposition field consumed by [`solve_toolpath_exact_fea`].
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ToolpathField {
    pub roads: Vec<ToolpathRoadSample>,
    pub seam_points: Vec<[f32; 3]>,
    pub layer_height_mm: f32,
    pub nozzle_mm: f32,
}

impl ToolpathField {
    /// Synthesize a physically consistent toolpath field (outer/inner perimeters with exact
    /// mesh-slice tangents, alternating `±45°` infill, unsupported bridge strands, and optional
    /// aligned Z-seam) directly from any `SceneMesh` so toolpath-exact FEA runs standalone.
    pub fn synthesized_from_mesh(
        mesh: &SceneMesh,
        layer_mm: f32,
        infill_density: f32,
        seam_pos: Option<[f32; 2]>,
    ) -> Self {
        let layer_h = layer_mm.clamp(0.05, 1.0);
        let nozzle = 0.4_f32;
        let density = infill_density.clamp(0.10, 1.0);

        let mut part_ids: Vec<u32> = mesh
            .parts
            .iter()
            .filter(|p| matches!(p.kind, PartKind::Printed))
            .map(|p| p.part_id)
            .collect();
        if part_ids.is_empty() {
            part_ids = mesh.parts.iter().map(|p| p.part_id).collect();
        }
        if part_ids.is_empty() {
            return Self {
                roads: Vec::new(),
                seam_points: Vec::new(),
                layer_height_mm: layer_h,
                nozzle_mm: nozzle,
            };
        }

        let mut bounds = Aabb::EMPTY;
        let mut bvhs = Vec::new();
        for &pid in &part_ids {
            if let Some(p) = mesh.parts.iter().find(|p| p.part_id == pid) {
                bounds.include_aabb(p.bounds);
            }
            let bvh = MeshBvh::from_part(mesh, pid);
            if !bvh.is_empty() {
                bvhs.push(bvh);
            }
        }
        if !bounds.is_valid() {
            return Self {
                roads: Vec::new(),
                seam_points: Vec::new(),
                layer_height_mm: layer_h,
                nozzle_mm: nozzle,
            };
        }

        // Collect triangles of target parts once for fast planar slice extraction
        let mut tris: Vec<[Vec3; 3]> = Vec::new();
        for tri in mesh.indices.as_chunks::<3>().0 {
            let v0 = mesh.vertices[tri[0] as usize];
            if !part_ids.contains(&v0.part_id) {
                continue;
            }
            tris.push([
                Vec3::from_array(v0.pos),
                Vec3::from_array(mesh.vertices[tri[1] as usize].pos),
                Vec3::from_array(mesh.vertices[tri[2] as usize].pos),
            ]);
        }

        let sz = bounds.size();
        let raw_layers = ((sz.z / layer_h).ceil() as usize).max(1);
        let layer_stride = (raw_layers / 28).max(1);
        let seam_radius = 1.5 * nozzle;

        let mut roads = Vec::new();
        let mut seam_points = Vec::new();

        for layer_idx in (0..raw_layers).step_by(layer_stride) {
            let z = (bounds.min.z + (layer_idx as f32 + 0.5) * layer_h)
                .min(bounds.max.z - 1e-3)
                .max(bounds.min.z + 1e-3);

            // 1. Slice triangles at Z to obtain exact outer perimeter tangents
            let mut layer_perim_samples: Vec<ToolpathRoadSample> = Vec::new();
            for &[a, b, c] in &tris {
                if let Some((p0, p1)) = intersect_triangle_z_plane(a, b, c, z) {
                    let dx = p1[0] - p0[0];
                    let dy = p1[1] - p0[1];
                    let seg_len = dx.hypot(dy);
                    if seg_len < 1e-4 {
                        continue;
                    }
                    let tx = dx / seg_len;
                    let ty = dy / seg_len;
                    // Subdivide long edges so perimeter coverage is uniform
                    let sub_n = ((seg_len / 2.5).ceil() as usize).clamp(1, 16);
                    for s in 0..sub_n {
                        let frac = (s as f32 + 0.5) / sub_n as f32;
                        let mx = p0[0] + dx * frac;
                        let my = p0[1] + dy * frac;
                        // Test bridge support slightly inside the part along the inward normal
                        // (probing directly on a vertical wall boundary has ambiguous ray-cast parity)
                        let nx_in = -ty * 0.25;
                        let ny_in = tx * 0.25;
                        let probe_cur_a = Vec3::new(mx + nx_in, my + ny_in, z);
                        let probe_cur_b = Vec3::new(mx - nx_in, my - ny_in, z);
                        let probe_below = if bvhs.iter().any(|bvh| bvh.point_inside(probe_cur_a)) {
                            Some(Vec3::new(mx + nx_in, my + ny_in, z - layer_h * 1.2))
                        } else if bvhs.iter().any(|bvh| bvh.point_inside(probe_cur_b)) {
                            Some(Vec3::new(mx - nx_in, my - ny_in, z - layer_h * 1.2))
                        } else {
                            None
                        };
                        let is_bridge = layer_idx > 0
                            && z - layer_h * 1.2 > bounds.min.z + 0.05
                            && probe_below
                                .is_some_and(|pb| !bvhs.iter().any(|bvh| bvh.point_inside(pb)));
                        let kind = if is_bridge {
                            RoadVoxelKind::Bridge
                        } else {
                            RoadVoxelKind::OuterPerimeter
                        };
                        layer_perim_samples.push(ToolpathRoadSample {
                            center: [mx, my, z],
                            tangent_xy: [tx, ty],
                            kind,
                            infill_density: 1.0,
                            layer_z: z,
                        });
                    }
                }
            }

            // 2. Place seam marker at nearest perimeter sample to `seam_pos` (if provided)
            if let Some([sx, sy]) = seam_pos {
                let mut best_idx = None;
                let mut best_d2 = f32::INFINITY;
                for (i, sample) in layer_perim_samples.iter().enumerate() {
                    let dx = sample.center[0] - sx;
                    let dy = sample.center[1] - sy;
                    let d2 = dx * dx + dy * dy;
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_idx = Some(i);
                    }
                }
                let (seam_pt, seam_tan) = if let Some(bi) = best_idx {
                    let s = layer_perim_samples[bi];
                    ([s.center[0], s.center[1], z], s.tangent_xy)
                } else {
                    ([sx, sy, z], [1.0, 0.0])
                };
                seam_points.push(seam_pt);
                for sample in &mut layer_perim_samples {
                    let d = (sample.center[0] - seam_pt[0]).hypot(sample.center[1] - seam_pt[1]);
                    if d <= seam_radius {
                        sample.kind = RoadVoxelKind::Seam;
                    }
                }
                layer_perim_samples.push(ToolpathRoadSample {
                    center: seam_pt,
                    tangent_xy: seam_tan,
                    kind: RoadVoxelKind::Seam,
                    infill_density: 1.0,
                    layer_z: z,
                });
            }

            // 3. Emit inner perimeter & alternating ±45° infill samples inside cross-section
            let step_xy = (sz.x.max(sz.y) / 14.0).clamp(1.2, 4.0);
            let nx = ((sz.x / step_xy).ceil() as usize).clamp(2, 20);
            let ny = ((sz.y / step_xy).ceil() as usize).clamp(2, 20);
            let inv_s2 = std::f32::consts::FRAC_1_SQRT_2;
            let infill_tan = if layer_idx % 2 == 0 {
                [inv_s2, inv_s2]
            } else {
                [-inv_s2, inv_s2]
            };

            for iy in 0..ny {
                let y = bounds.min.y + ((iy as f32 + 0.5) / ny as f32) * sz.y;
                for ix in 0..nx {
                    let x = bounds.min.x + ((ix as f32 + 0.5) / nx as f32) * sz.x;
                    let p = Vec3::new(x, y, z);
                    if !bvhs.is_empty() && !bvhs.iter().any(|bvh| bvh.point_inside(p)) {
                        continue;
                    }
                    // Distance to nearest perimeter sample on this slice
                    let mut min_perim_d = f32::INFINITY;
                    let mut perim_tan = infill_tan;
                    for s in &layer_perim_samples {
                        let d = (s.center[0] - x).hypot(s.center[1] - y);
                        if d < min_perim_d {
                            min_perim_d = d;
                            perim_tan = s.tangent_xy;
                        }
                    }
                    let is_bridge = layer_idx > 0
                        && !bvhs.is_empty()
                        && !bvhs
                            .iter()
                            .any(|bvh| bvh.point_inside(Vec3::new(x, y, z - layer_h * 1.1)));
                    let (kind, tan, rho) = if is_bridge {
                        (RoadVoxelKind::Bridge, perim_tan, 1.0)
                    } else if min_perim_d <= 2.2 * nozzle {
                        (RoadVoxelKind::InnerPerimeter, perim_tan, 1.0)
                    } else {
                        (RoadVoxelKind::Infill, infill_tan, density)
                    };
                    roads.push(ToolpathRoadSample {
                        center: [x, y, z],
                        tangent_xy: tan,
                        kind,
                        infill_density: rho,
                        layer_z: z,
                    });
                }
            }

            roads.extend(layer_perim_samples);
        }

        Self {
            roads,
            seam_points,
            layer_height_mm: layer_h,
            nozzle_mm: nozzle,
        }
    }

    /// Upgrade all aligned `Seam` road samples to `ScarfSeam` (modeling ramped scarf-joint welds).
    pub fn with_scarf_seams(mut self) -> Self {
        for r in &mut self.roads {
            if r.kind == RoadVoxelKind::Seam {
                r.kind = RoadVoxelKind::ScarfSeam;
            }
        }
        self
    }
}

/// Calibrated spool strength override measured from a physical tensile/bending coupon
/// (`parts calibrate strength`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpoolStrengthOverride {
    pub e_xy_mpa: f64,
    pub e_z_mpa: f64,
    pub yield_xy_mpa: f64,
    pub yield_z_mpa: f64,
    pub coupon_id: String,
}

impl SpoolStrengthOverride {
    /// Apply calibrated moduli and strengths onto baseline `FilamentProps`, scaling shear
    /// modulus proportionally so the resulting orthotropic tensor remains strictly SPD.
    pub fn apply_to(&self, base: FilamentProps) -> FilamentProps {
        let e_xy = self.e_xy_mpa.max(10.0);
        let e_z = self.e_z_mpa.max(10.0);
        let base_geo = (base.e_xy_mpa * base.e_z_mpa).sqrt().max(1.0);
        let new_geo = (e_xy * e_z).sqrt();
        let g_xz = (base.g_xz_mpa * (new_geo / base_geo)).max(5.0);
        // Ensure Poisson ratios keep compliance SPD even for extreme anisotropy overrides
        let ratio = (e_z / e_xy).clamp(0.05, 4.0);
        let nu_xz = base.nu_xz.min(0.45 * ratio.sqrt().min(1.0));
        FilamentProps {
            e_xy_mpa: e_xy,
            e_z_mpa: e_z,
            g_xz_mpa: g_xz,
            nu_xz,
            yield_xy_mpa: self.yield_xy_mpa.max(0.5),
            yield_z_mpa: self.yield_z_mpa.max(0.5),
            ..base
        }
    }
}

/// Configuration for [`solve_toolpath_exact_fea`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolpathFeaConfig {
    pub material: FilamentKind,
    pub orientation: PrintOrientation,
    pub load_n: f32,
    pub target_voxels_longest: usize,
    pub required_safety_factor: f32,
    pub spool_override: Option<SpoolStrengthOverride>,
}

impl Default for ToolpathFeaConfig {
    fn default() -> Self {
        Self {
            material: FilamentKind::Petg,
            orientation: PrintOrientation::UprightZ,
            load_n: 35.0,
            target_voxels_longest: 18,
            required_safety_factor: 1.5,
            spool_override: None,
        }
    }
}

/// Structural verdict produced by toolpath-exact anisotropic H8 FEA.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolpathFeaResult {
    pub element_count: usize,
    pub dof_count: usize,
    pub pcg_iterations: usize,
    pub residual: f64,
    pub max_deflection_mm: f32,
    pub peak_von_mises_mpa: f32,
    pub peak_seam_stress_mpa: f32,
    pub seam_safety_factor: f32,
    pub xy_safety_factor: f32,
    pub z_safety_factor: f32,
    pub worst_road_kind: RoadVoxelKind,
    pub seam_initiation_detected: bool,
    pub per_vertex_stress: StressField,
    pub passed: bool,
    pub provenance: String,
}

/// Engineering-strain Voigt rotation matrix `R_eps(theta)` about the build `+Z` axis
/// mapping world engineering strains `[ε_xx, ε_yy, ε_zz, γ_yz, γ_xz, γ_xy]` into the
/// local road frame rotated by `theta_rad` (`e_1 = (cos θ, sin θ, 0)`).
pub fn voigt_strain_rotation_z(theta_rad: f64) -> [[f64; 6]; 6] {
    let (s, c) = theta_rad.sin_cos();
    let c2 = c * c;
    let s2 = s * s;
    let cs = c * s;
    [
        [c2, s2, 0.0, 0.0, 0.0, cs],
        [s2, c2, 0.0, 0.0, 0.0, -cs],
        [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, c, -s, 0.0],
        [0.0, 0.0, 0.0, s, c, 0.0],
        [-2.0 * cs, 2.0 * cs, 0.0, 0.0, 0.0, c2 - s2],
    ]
}

/// Construct the local-road rotated 6×6 orthotropic stiffness tensor
/// `C_world = R(θ)^T C_local R(θ)` for a voxel of kind `kind` and local tangent angle `theta_rad`.
pub fn rotated_orthotropic_stiffness(
    props: FilamentProps,
    orientation: PrintOrientation,
    theta_rad: f64,
    kind: RoadVoxelKind,
    infill_density: f32,
) -> [[f64; 6]; 6] {
    let mod_scale = kind.modulus_factor(infill_density);

    // Local frame: 1 = along road tangent, 2 = transverse in-plane bead bond, 3 = build axis Z.
    let is_iso = matches!(kind, RoadVoxelKind::SolidMetal)
        || (props.e_xy_mpa - props.e_z_mpa).abs() < 1e-3 * props.e_xy_mpa;

    let e1 = props.e_xy_mpa * mod_scale;
    let e2 = if is_iso {
        e1
    } else {
        // Transverse road-to-road in-plane bond is slightly softer than bead-axial filament
        props.e_xy_mpa * 0.85 * mod_scale
    };
    let e3 = props.e_z_mpa * mod_scale;
    let nu12 = props.nu_xy.clamp(0.05, 0.44);
    let nu13 = props.nu_xz.clamp(0.05, 0.44);
    let nu23 = (props.nu_xz * (e2 / e1).sqrt()).clamp(0.05, 0.44);
    let g12 = (props.g_xy_mpa() * mod_scale).max(1.0);
    let g13 = (props.g_xz_mpa * mod_scale).max(1.0);
    let g23 = if is_iso {
        g13
    } else {
        (props.g_xz_mpa * 0.92 * mod_scale).max(1.0)
    };

    // 3x3 symmetric normal compliance matrix in local (1, 2, 3) frame
    let s_norm = [
        [1.0 / e1, -nu12 / e1, -nu13 / e1],
        [-nu12 / e1, 1.0 / e2, -nu23 / e2],
        [-nu13 / e1, -nu23 / e2, 1.0 / e3],
    ];
    let c_norm = invert_3x3(s_norm);

    let mut c_local = [[0.0f64; 6]; 6];
    for r in 0..3 {
        c_local[r][..3].copy_from_slice(&c_norm[r]);
    }
    c_local[3][3] = g23;
    c_local[4][4] = g13;
    c_local[5][5] = g12;

    // Rotate within the print layer plane by local road tangent angle θ: C_layer = R(θ)^T C_local R(θ)
    let r_z = voigt_strain_rotation_z(theta_rad);
    let c_layer = congruence_rt_c_r(&r_z, &c_local);

    // Map layer frame (1, 2, 3=build) to world frame according to PrintOrientation
    let p_ori = orientation_strain_permutation(orientation);
    let c_world = congruence_rt_c_r(&p_ori, &c_layer);
    debug_assert!(is_stiffness_spd(&c_world));
    c_world
}

/// Solve toolpath-exact anisotropic H8 FEA on `doc` + `mesh` using per-voxel road tangents,
/// kind-specific knockdowns (`OuterPerimeter`, `InnerPerimeter`, `Infill`, `Bridge`, `Seam`,
/// `ScarfSeam`, `SolidMetal`), and optional calibrated [`SpoolStrengthOverride`].
pub fn solve_toolpath_exact_fea(
    doc: &PartDoc,
    mesh: &SceneMesh,
    field: &ToolpathField,
    cfg: &ToolpathFeaConfig,
) -> ToolpathFeaResult {
    let eff_material = if matches!(doc.model_kind, ModelKind::ServoBracket)
        && cfg.material == FilamentKind::Petg
        && doc.material.to_ascii_uppercase().contains("6061")
    {
        FilamentKind::Aluminum6061
    } else {
        cfg.material
    };
    let mut props = eff_material.props();
    if let Some(ref ovr) = cfg.spool_override {
        props = ovr.apply_to(props);
    }

    let Some(prob) = build_mesh_toolpath_voxel_problem(doc, mesh, field, eff_material, cfg) else {
        return ToolpathFeaResult {
            element_count: 0,
            dof_count: 0,
            pcg_iterations: 0,
            residual: 0.0,
            max_deflection_mm: 0.0,
            peak_von_mises_mpa: 0.0,
            peak_seam_stress_mpa: 0.0,
            seam_safety_factor: 99.9,
            xy_safety_factor: 99.9,
            z_safety_factor: 99.9,
            worst_road_kind: RoadVoxelKind::OuterPerimeter,
            seam_initiation_detected: false,
            per_vertex_stress: StressField::default(),
            passed: false,
            provenance: "Toolpath voxelization produced zero active elements".into(),
        };
    };

    solve_toolpath_voxel_problem(prob, props, eff_material, Some(mesh), cfg)
}

/// Solve toolpath-exact anisotropic H8 FEA on a direct rectangular box cantilever
/// `[0, L] × [0, W] × [0, H]` fixed at `x = 0` with downward tip load `-load_n` in `-Z` at `x = L`.
pub fn solve_toolpath_exact_box_cantilever(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    field: &ToolpathField,
    cfg: &ToolpathFeaConfig,
) -> ToolpathFeaResult {
    let mut props = cfg.material.props();
    if let Some(ref ovr) = cfg.spool_override {
        props = ovr.apply_to(props);
    }

    let nz = if cfg.target_voxels_longest >= 20 {
        6
    } else {
        4
    };
    let hz = f64::from(height_mm.max(0.5)) / nz as f64;
    let nx = ((f64::from(length_mm.max(1.0)) / hz).round() as usize).clamp(10, 36);
    let ny = if f64::from(width_mm) > 2.2 * f64::from(height_mm) {
        4
    } else {
        2
    };
    let hx = f64::from(length_mm.max(1.0)) / nx as f64;
    let hy = f64::from(width_mm.max(0.5)) / ny as f64;

    let active = vec![true; nx * ny * nz];
    let grid = TpVoxelGrid::from_active_mask(
        Vec3::ZERO,
        hx,
        hy,
        hz,
        nx,
        ny,
        nz,
        &active,
        field,
        cfg.material,
    );

    let n_dofs = grid.node_coords.len() * 3;
    let mut fixed = vec![false; n_dofs];
    let mut rhs = vec![0.0f64; n_dofs];

    for iz in 0..=nz {
        for iy in 0..=ny {
            if let Some(ni) = grid.compact_node(0, iy, iz) {
                fixed[3 * ni] = true;
                fixed[3 * ni + 1] = true;
                fixed[3 * ni + 2] = true;
            }
        }
    }

    let mut tip_nodes = Vec::new();
    let mut w_sum = 0.0f64;
    for iz in 0..=nz {
        for iy in 0..=ny {
            if let Some(ni) = grid.compact_node(nx, iy, iz) {
                let wy = if iy == 0 || iy == ny { 0.5 } else { 1.0 };
                let wz = if iz == 0 || iz == nz { 0.5 } else { 1.0 };
                let w = wy * wz;
                tip_nodes.push((ni, w));
                w_sum += w;
            }
        }
    }
    let load = f64::from(cfg.load_n);
    if w_sum > 0.0 {
        for &(ni, w) in &tip_nodes {
            rhs[3 * ni + 2] = -load * (w / w_sum);
        }
    }

    let prob = TpVoxelProblem {
        grid,
        fixed,
        rhs,
        default_face: "cantilever.root".into(),
    };
    solve_toolpath_voxel_problem(prob, props, cfg.material, None, cfg)
}

// ---------- Internal H8 Per-Voxel Rotated Tensor FEA Kernel ----------

const H8_SIGNS: [(f64, f64, f64); 8] = [
    (-1.0, -1.0, -1.0),
    (1.0, -1.0, -1.0),
    (1.0, 1.0, -1.0),
    (-1.0, 1.0, -1.0),
    (-1.0, -1.0, 1.0),
    (1.0, -1.0, 1.0),
    (1.0, 1.0, 1.0),
    (-1.0, 1.0, 1.0),
];

const H8_OFFSETS: [(usize, usize, usize); 8] = [
    (0, 0, 0),
    (1, 0, 0),
    (1, 1, 0),
    (0, 1, 0),
    (0, 0, 1),
    (1, 0, 1),
    (1, 1, 1),
    (0, 1, 1),
];

#[derive(Debug, Clone)]
struct TpVoxelElem {
    nodes: [usize; 8],
    center: Vec3,
    kind: RoadVoxelKind,
    theta_rad: f64,
    infill_density: f32,
    palette_idx: usize,
}

struct TpVoxelGrid {
    origin: Vec3,
    hx: f64,
    hy: f64,
    hz: f64,
    nx: usize,
    ny: usize,
    nz: usize,
    node_grid: Vec<usize>,
    node_coords: Vec<Vec3>,
    elements: Vec<TpVoxelElem>,
}

impl TpVoxelGrid {
    #[inline]
    fn grid_node_idx(&self, ix: usize, iy: usize, iz: usize) -> usize {
        (iz * (self.ny + 1) + iy) * (self.nx + 1) + ix
    }

    fn compact_node(&self, ix: usize, iy: usize, iz: usize) -> Option<usize> {
        let idx = self.node_grid[self.grid_node_idx(ix, iy, iz)];
        (idx != usize::MAX).then_some(idx)
    }

    #[allow(clippy::too_many_arguments)]
    fn from_active_mask(
        origin: Vec3,
        hx: f64,
        hy: f64,
        hz: f64,
        nx: usize,
        ny: usize,
        nz: usize,
        active: &[bool],
        field: &ToolpathField,
        material: FilamentKind,
    ) -> Self {
        let total_grid_nodes = (nx + 1) * (ny + 1) * (nz + 1);
        let mut node_grid = vec![usize::MAX; total_grid_nodes];
        let mut node_coords = Vec::new();
        let mut elements = Vec::new();
        let nozzle = if field.nozzle_mm > 1e-4 {
            field.nozzle_mm
        } else {
            0.4
        };
        let seam_margin = 1.5 * nozzle;
        let is_metal = matches!(material, FilamentKind::Aluminum6061);

        for iz in 0..nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    let ci = (iz * ny + iy) * nx + ix;
                    if !active[ci] {
                        continue;
                    }
                    let mut nodes = [0usize; 8];
                    for (local_i, &(dx, dy, dz)) in H8_OFFSETS.iter().enumerate() {
                        let gx = ix + dx;
                        let gy = iy + dy;
                        let gz = iz + dz;
                        let gidx = (gz * (ny + 1) + gy) * (nx + 1) + gx;
                        let compact = if node_grid[gidx] != usize::MAX {
                            node_grid[gidx]
                        } else {
                            let id = node_coords.len();
                            node_grid[gidx] = id;
                            node_coords.push(Vec3::new(
                                origin.x + (gx as f64 * hx) as f32,
                                origin.y + (gy as f64 * hy) as f32,
                                origin.z + (gz as f64 * hz) as f32,
                            ));
                            id
                        };
                        nodes[local_i] = compact;
                    }

                    let cx = origin.x + ((ix as f64 + 0.5) * hx) as f32;
                    let cy = origin.y + ((iy as f64 + 0.5) * hy) as f32;
                    let cz = origin.z + ((iz as f64 + 0.5) * hz) as f32;
                    let center = Vec3::new(cx, cy, cz);

                    let on_outer_boundary = ix == 0
                        || iy == 0
                        || iz == 0
                        || ix + 1 == nx
                        || iy + 1 == ny
                        || iz + 1 == nz
                        || !active[(iz * ny + iy) * nx + (ix - 1)]
                        || !active[(iz * ny + iy) * nx + (ix + 1)]
                        || !active[(iz * ny + (iy - 1)) * nx + ix]
                        || !active[(iz * ny + (iy + 1)) * nx + ix]
                        || !active[((iz - 1) * ny + iy) * nx + ix]
                        || !active[((iz + 1) * ny + iy) * nx + ix];

                    let (kind, theta_rad, infill_density) = classify_voxel_from_field(
                        center,
                        [hx as f32 * 0.5, hy as f32 * 0.5, hz as f32 * 0.5],
                        on_outer_boundary,
                        seam_margin,
                        field,
                        is_metal,
                    );

                    elements.push(TpVoxelElem {
                        nodes,
                        center,
                        kind,
                        theta_rad,
                        infill_density,
                        palette_idx: 0,
                    });
                }
            }
        }

        Self {
            origin,
            hx,
            hy,
            hz,
            nx,
            ny,
            nz,
            node_grid,
            node_coords,
            elements,
        }
    }
}

/// Map a voxel box `[center ± half_extents]` to its local road classification, road tangent
/// angle `theta_rad`, and local infill density.
fn classify_voxel_from_field(
    center: Vec3,
    half_ext: [f32; 3],
    on_outer_boundary: bool,
    seam_margin: f32,
    field: &ToolpathField,
    is_metal: bool,
) -> (RoadVoxelKind, f64, f32) {
    if is_metal {
        return (RoadVoxelKind::SolidMetal, 0.0, 1.0);
    }

    // 1. Check whether any seam point lies inside or within `1.5 * nozzle_mm` of this voxel's AABB
    let mut near_seam_point = false;
    for sp in &field.seam_points {
        let d = point_to_box_dist([sp[0], sp[1], sp[2]], center.to_array(), half_ext);
        if d <= seam_margin {
            near_seam_point = true;
            break;
        }
    }

    // 2. Find nearest road sample and check for any Seam/ScarfSeam road intersecting the voxel.
    //    For exterior skin voxels (`on_outer_boundary`), prefer perimeter/bridge/seam roads over
    //    sparse interior infill so coarse voxelization never misclassifies solid walls as infill.
    let mut best_d2 = f32::INFINITY;
    let mut best_sample: Option<&ToolpathRoadSample> = None;
    let mut best_shell_d2 = f32::INFINITY;
    let mut best_shell_sample: Option<&ToolpathRoadSample> = None;
    let mut best_seam_d = f32::INFINITY;
    let mut best_seam_sample: Option<&ToolpathRoadSample> = None;

    for r in &field.roads {
        let dx = r.center[0] - center.x;
        let dy = r.center[1] - center.y;
        let dz = r.center[2] - center.z;
        let d2 = dx * dx + dy * dy + dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            best_sample = Some(r);
        }
        if !matches!(r.kind, RoadVoxelKind::Infill) && d2 < best_shell_d2 {
            best_shell_d2 = d2;
            best_shell_sample = Some(r);
        }
        if r.kind.is_seam() {
            let bd = point_to_box_dist(r.center, center.to_array(), half_ext);
            if bd <= seam_margin && bd < best_seam_d {
                best_seam_d = bd;
                best_seam_sample = Some(r);
            }
        }
    }

    if let Some(s) = best_seam_sample {
        let theta = f64::from(s.tangent_xy[1]).atan2(f64::from(s.tangent_xy[0]));
        return (s.kind, theta, 1.0);
    }

    let chosen = if on_outer_boundary {
        best_shell_sample.or(best_sample)
    } else {
        best_sample
    };

    if let Some(r) = chosen {
        let theta = f64::from(r.tangent_xy[1]).atan2(f64::from(r.tangent_xy[0]));
        if near_seam_point {
            let kind = if field
                .roads
                .iter()
                .any(|sr| sr.kind == RoadVoxelKind::ScarfSeam)
            {
                RoadVoxelKind::ScarfSeam
            } else {
                RoadVoxelKind::Seam
            };
            return (kind, theta, 1.0);
        }
        let kind = if on_outer_boundary && r.kind == RoadVoxelKind::Infill {
            RoadVoxelKind::OuterPerimeter
        } else {
            r.kind
        };
        return (kind, theta, r.infill_density.clamp(0.10, 1.0));
    }

    let fallback_kind = if near_seam_point {
        RoadVoxelKind::Seam
    } else if on_outer_boundary {
        RoadVoxelKind::OuterPerimeter
    } else {
        RoadVoxelKind::Infill
    };
    (fallback_kind, 0.0, 1.0)
}

#[inline]
fn point_to_box_dist(pt: [f32; 3], center: [f32; 3], half: [f32; 3]) -> f32 {
    let dx = ((pt[0] - center[0]).abs() - half[0]).max(0.0);
    let dy = ((pt[1] - center[1]).abs() - half[1]).max(0.0);
    let dz = ((pt[2] - center[2]).abs() - half[2]).max(0.0);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

struct TpVoxelProblem {
    grid: TpVoxelGrid,
    fixed: Vec<bool>,
    rhs: Vec<f64>,
    default_face: String,
}

fn build_mesh_toolpath_voxel_problem(
    doc: &PartDoc,
    mesh: &SceneMesh,
    field: &ToolpathField,
    material: FilamentKind,
    cfg: &ToolpathFeaConfig,
) -> Option<TpVoxelProblem> {
    let mut part_ids: Vec<u32> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .map(|p| p.part_id)
        .collect();
    if part_ids.is_empty() {
        part_ids = mesh.parts.iter().map(|p| p.part_id).collect();
    }
    if part_ids.is_empty() {
        return None;
    }

    let mut bounds = Aabb::EMPTY;
    let mut bvhs = Vec::new();
    for &pid in &part_ids {
        if let Some(p) = mesh.parts.iter().find(|p| p.part_id == pid) {
            bounds.include_aabb(p.bounds);
        }
        let bvh = MeshBvh::from_part(mesh, pid);
        if !bvh.is_empty() {
            bvhs.push(bvh);
        }
    }
    if !bounds.is_valid() || bvhs.is_empty() {
        return None;
    }

    let sz = bounds.size();
    let max_dim = sz.x.max(sz.y).max(sz.z).max(1.0);
    let min_dim = sz.x.min(sz.y).min(sz.z).max(0.5);
    let target = cfg.target_voxels_longest.clamp(8, 24);
    let mut h = f64::from(max_dim) / target as f64;
    let thin_h = f64::from(min_dim) / 3.0;
    if thin_h < h {
        let c_cells = (f64::from(sz.x) / thin_h).round().max(1.0)
            * (f64::from(sz.y) / thin_h).round().max(1.0)
            * (f64::from(sz.z) / thin_h).round().max(1.0);
        if c_cells <= 6_000.0 {
            h = thin_h;
        }
    }

    let nx = ((f64::from(sz.x) / h).round() as usize).clamp(3, 28);
    let ny = ((f64::from(sz.y) / h).round() as usize).clamp(3, 28);
    let nz = ((f64::from(sz.z) / h).round() as usize).clamp(3, 28);
    let hx = f64::from(sz.x) / nx as f64;
    let hy = f64::from(sz.y) / ny as f64;
    let hz = f64::from(sz.z) / nz as f64;

    let mut active = vec![false; nx * ny * nz];
    for iz in 0..nz {
        let z = bounds.min.z + ((iz as f64 + 0.5) * hz) as f32;
        for iy in 0..ny {
            let y = bounds.min.y + ((iy as f64 + 0.5) * hy) as f32;
            for ix in 0..nx {
                let x = bounds.min.x + ((ix as f64 + 0.5) * hx) as f32;
                let pt = Vec3::new(x, y, z);
                if bvhs.iter().any(|b| b.point_inside(pt)) {
                    active[(iz * ny + iy) * nx + ix] = true;
                }
            }
        }
    }

    if !active.iter().any(|&a| a) {
        return None;
    }

    enum Mode {
        BottomFixedTopSide(usize),
        MinXFixedMaxXDown,
        MinYFixedMaxYDown,
    }

    let (mode, default_face) = match &doc.model_kind {
        ModelKind::BearingBlock | ModelKind::ServoBracket => {
            (Mode::BottomFixedTopSide(0), "housing.tower".into())
        }
        ModelKind::ActuatorPod => (Mode::BottomFixedTopSide(0), "pod_housing.flange".into()),
        ModelKind::CableClip => (Mode::MinXFixedMaxXDown, "clamp.neck".into()),
        _ => {
            if sz.z >= sz.x && sz.z >= sz.y {
                let axis = if sz.x <= sz.y { 0 } else { 1 };
                (Mode::BottomFixedTopSide(axis), "part.base".into())
            } else if sz.x >= sz.y {
                (Mode::MinXFixedMaxXDown, "part.root".into())
            } else {
                (Mode::MinYFixedMaxYDown, "part.root".into())
            }
        }
    };

    let mut seeds = Vec::new();
    match mode {
        Mode::BottomFixedTopSide(_) => {
            for iy in 0..ny {
                for ix in 0..nx {
                    if active[iy * nx + ix] {
                        seeds.push((ix, iy, 0));
                    }
                }
            }
        }
        Mode::MinXFixedMaxXDown => {
            for iz in 0..nz {
                for iy in 0..ny {
                    if active[(iz * ny + iy) * nx] {
                        seeds.push((0, iy, iz));
                    }
                }
            }
        }
        Mode::MinYFixedMaxYDown => {
            for iz in 0..nz {
                for ix in 0..nx {
                    if active[(iz * ny) * nx + ix] {
                        seeds.push((ix, 0, iz));
                    }
                }
            }
        }
    }
    if !seeds.is_empty() {
        keep_connected(nx, ny, nz, &mut active, &seeds);
    }
    if !active.iter().any(|&a| a) {
        return None;
    }

    let grid =
        TpVoxelGrid::from_active_mask(bounds.min, hx, hy, hz, nx, ny, nz, &active, field, material);
    let n_dofs = grid.node_coords.len() * 3;
    let mut fixed = vec![false; n_dofs];
    let mut rhs = vec![0.0f64; n_dofs];
    let load = f64::from(cfg.load_n);

    match mode {
        Mode::BottomFixedTopSide(load_axis) => {
            for iy in 0..=ny {
                for ix in 0..=nx {
                    if let Some(ni) = grid.compact_node(ix, iy, 0) {
                        fixed[3 * ni] = true;
                        fixed[3 * ni + 1] = true;
                        fixed[3 * ni + 2] = true;
                    }
                }
            }
            let mut top_nodes = Vec::new();
            for iz in (1..=nz).rev() {
                for iy in 0..=ny {
                    for ix in 0..=nx {
                        if let Some(ni) = grid.compact_node(ix, iy, iz) {
                            top_nodes.push(ni);
                        }
                    }
                }
                if !top_nodes.is_empty() {
                    break;
                }
            }
            let cnt = top_nodes.len().max(1) as f64;
            for ni in top_nodes {
                rhs[3 * ni + load_axis] = load / cnt;
            }
        }
        Mode::MinXFixedMaxXDown => {
            for iz in 0..=nz {
                for iy in 0..=ny {
                    if let Some(ni) = grid.compact_node(0, iy, iz) {
                        fixed[3 * ni] = true;
                        fixed[3 * ni + 1] = true;
                        fixed[3 * ni + 2] = true;
                    }
                }
            }
            let mut tip_nodes = Vec::new();
            for ix in (1..=nx).rev() {
                for iz in 0..=nz {
                    for iy in 0..=ny {
                        if let Some(ni) = grid.compact_node(ix, iy, iz) {
                            tip_nodes.push(ni);
                        }
                    }
                }
                if !tip_nodes.is_empty() {
                    break;
                }
            }
            let cnt = tip_nodes.len().max(1) as f64;
            for ni in tip_nodes {
                rhs[3 * ni + 2] = -load / cnt;
            }
        }
        Mode::MinYFixedMaxYDown => {
            for iz in 0..=nz {
                for ix in 0..=nx {
                    if let Some(ni) = grid.compact_node(ix, 0, iz) {
                        fixed[3 * ni] = true;
                        fixed[3 * ni + 1] = true;
                        fixed[3 * ni + 2] = true;
                    }
                }
            }
            let mut tip_nodes = Vec::new();
            for iy in (1..=ny).rev() {
                for iz in 0..=nz {
                    for ix in 0..=nx {
                        if let Some(ni) = grid.compact_node(ix, iy, iz) {
                            tip_nodes.push(ni);
                        }
                    }
                }
                if !tip_nodes.is_empty() {
                    break;
                }
            }
            let cnt = tip_nodes.len().max(1) as f64;
            for ni in tip_nodes {
                rhs[3 * ni + 2] = -load / cnt;
            }
        }
    }

    Some(TpVoxelProblem {
        grid,
        fixed,
        rhs,
        default_face,
    })
}

struct MaterialPaletteEntry {
    ke: [[f64; 24]; 24],
    db_center: [[f64; 24]; 6],
    db_gauss: [[[f64; 24]; 6]; 8],
}

fn solve_toolpath_voxel_problem(
    mut prob: TpVoxelProblem,
    props: FilamentProps,
    material: FilamentKind,
    mesh: Option<&SceneMesh>,
    cfg: &ToolpathFeaConfig,
) -> ToolpathFeaResult {
    // Build compact palette of unique rotated (kind, 2-degree bucket, density %) element matrices
    let mut palette_map: HashMap<(RoadVoxelKind, i16, u8), usize> = HashMap::new();
    let mut palette: Vec<MaterialPaletteEntry> = Vec::new();
    let gp = 1.0 / 3.0_f64.sqrt();
    let b_center = h8_b_matrix(prob.grid.hx, prob.grid.hy, prob.grid.hz, 0.0, 0.0, 0.0);
    let mut b_gauss = [[[0.0f64; 24]; 6]; 8];
    for (gi, &(sx, sy, sz)) in H8_SIGNS.iter().enumerate() {
        b_gauss[gi] = h8_b_matrix(
            prob.grid.hx,
            prob.grid.hy,
            prob.grid.hz,
            sx * gp,
            sy * gp,
            sz * gp,
        );
    }

    for elem in &mut prob.grid.elements {
        // Normalize angle to [0, pi) because road tangent +t and -t have identical stiffness
        let mut deg = elem.theta_rad.to_degrees().rem_euclid(180.0);
        if deg >= 179.0 {
            deg = 0.0;
        }
        let deg_bucket = (deg / 2.0).round() as i16 * 2;
        let rho_pct = (elem.infill_density.clamp(0.10, 1.0) * 100.0).round() as u8;
        let key = (elem.kind, deg_bucket, rho_pct);
        let pidx = if let Some(&idx) = palette_map.get(&key) {
            idx
        } else {
            let theta = f64::from(deg_bucket).to_radians();
            let c_world = rotated_orthotropic_stiffness(
                props,
                cfg.orientation,
                theta,
                elem.kind,
                f32::from(rho_pct) * 0.01,
            );
            let ke = h8_element_stiffness(prob.grid.hx, prob.grid.hy, prob.grid.hz, &c_world);
            let db_center = mat6_mul_6x24(&c_world, &b_center);
            let mut db_gauss = [[[0.0f64; 24]; 6]; 8];
            for gi in 0..8 {
                db_gauss[gi] = mat6_mul_6x24(&c_world, &b_gauss[gi]);
            }
            let idx = palette.len();
            palette.push(MaterialPaletteEntry {
                ke,
                db_center,
                db_gauss,
            });
            palette_map.insert(key, idx);
            idx
        };
        elem.palette_idx = pidx;
    }

    // Solve K u = f matrix-free via Jacobi-preconditioned Conjugate Gradient
    let n_dofs = prob.rhs.len();
    let max_iters = (n_dofs * 2).clamp(2000, 6000);
    let (u, pcg_iterations, residual) = solve_pcg_heterogeneous(
        &prob.grid.elements,
        &palette,
        &prob.fixed,
        &prob.rhs,
        1e-6,
        max_iters,
    );

    let mut max_disp = 0.0f64;
    for ni in 0..prob.grid.node_coords.len() {
        let d = (u[3 * ni].powi(2) + u[3 * ni + 1].powi(2) + u[3 * ni + 2].powi(2)).sqrt();
        if d > max_disp {
            max_disp = d;
        }
    }

    // Gauss-to-corner extrapolation weights
    let s3 = 3.0_f64.sqrt();
    let mut extrap = [[0.0f64; 8]; 8];
    for (ci, &(cx, cy, cz)) in H8_SIGNS.iter().enumerate() {
        for (gi, &(gx, gy, gz)) in H8_SIGNS.iter().enumerate() {
            extrap[ci][gi] =
                0.125 * (1.0 + s3 * cx * gx) * (1.0 + s3 * cy * gy) * (1.0 + s3 * cz * gz);
        }
    }

    let n_nodes = prob.grid.node_coords.len();
    let mut nodal_sum = vec![[0.0f64; 6]; n_nodes];
    let mut nodal_cnt = vec![0u32; n_nodes];
    let mut elem_vm = Vec::with_capacity(prob.grid.elements.len());
    let mut elem_inter = Vec::with_capacity(prob.grid.elements.len());

    let mut peak_vm = 0.0f64;
    let mut peak_seam_stress = 0.0f64;
    let mut has_seam_elem = false;
    let mut min_xy_sf = f64::INFINITY;
    let mut min_z_sf = f64::INFINITY;
    let mut min_seam_sf = f64::INFINITY;
    let mut worst_sf = f64::INFINITY;
    let mut worst_road_kind = if matches!(material, FilamentKind::Aluminum6061) {
        RoadVoxelKind::SolidMetal
    } else {
        RoadVoxelKind::OuterPerimeter
    };

    let is_metal = matches!(material, FilamentKind::Aluminum6061);

    for elem in &prob.grid.elements {
        let mut ue = [0.0f64; 24];
        for (a, &ni) in elem.nodes.iter().enumerate() {
            let base = 3 * ni;
            ue[3 * a] = u[base];
            ue[3 * a + 1] = u[base + 1];
            ue[3 * a + 2] = u[base + 2];
        }
        let ent = &palette[elem.palette_idx];

        // Centroid & corner stresses
        let mut s_center = [0.0f64; 6];
        for (slot, row) in s_center.iter_mut().zip(ent.db_center.iter()) {
            *slot = row.iter().zip(ue.iter()).map(|(a, b)| a * b).sum();
        }

        let mut g_stress = [[0.0f64; 6]; 8];
        for (g_row, db_g) in g_stress.iter_mut().zip(ent.db_gauss.iter()) {
            for (slot, db_row) in g_row.iter_mut().zip(db_g.iter()) {
                *slot = db_row.iter().zip(ue.iter()).map(|(a, b)| a * b).sum();
            }
        }
        let mut elem_peak_vm = von_mises(s_center);
        let (mut elem_peak_xy, mut elem_peak_z) = directional_stresses(s_center, cfg.orientation);

        for (ci, &ni) in elem.nodes.iter().enumerate() {
            let mut corner_s = [0.0f64; 6];
            for (&w, g_row) in extrap[ci].iter().zip(g_stress.iter()) {
                for (c_slot, &gv) in corner_s.iter_mut().zip(g_row.iter()) {
                    *c_slot += w * gv;
                }
            }
            for (sum_slot, &cv) in nodal_sum[ni].iter_mut().zip(corner_s.iter()) {
                *sum_slot += cv;
            }
            nodal_cnt[ni] += 1;

            let c_vm = von_mises(corner_s);
            let (c_xy, c_z) = directional_stresses(corner_s, cfg.orientation);
            if c_vm > elem_peak_vm {
                elem_peak_vm = c_vm;
            }
            if c_xy > elem_peak_xy {
                elem_peak_xy = c_xy;
            }
            if c_z > elem_peak_z {
                elem_peak_z = c_z;
            }
        }

        elem_vm.push(elem_peak_vm);
        elem_inter.push(elem_peak_z);
        if elem_peak_vm > peak_vm {
            peak_vm = elem_peak_vm;
        }

        let k_xy = elem.kind.strength_factor(elem.infill_density);
        let k_z = elem.kind.interlayer_strength_factor(elem.infill_density);

        // Bulk in-plane safety factor (using un-knocked-down perimeter yield for seam voxels so
        // `seam_safety_factor` cleanly isolates the weld knockdown from bulk `xy_safety_factor`)
        let bulk_k_xy = if elem.kind.is_seam() { 1.0 } else { k_xy };
        let bulk_xy_sf = (props.yield_xy_mpa * bulk_k_xy) / elem_peak_xy.max(1e-4);
        let local_z_sf = if is_metal {
            props.yield_z_mpa / elem_peak_vm.max(1e-4)
        } else {
            (props.yield_z_mpa * k_z) / elem_peak_z.max(1e-4)
        };

        if bulk_xy_sf < min_xy_sf {
            min_xy_sf = bulk_xy_sf;
        }
        if local_z_sf < min_z_sf {
            min_z_sf = local_z_sf;
        }

        let local_eff_sf = if elem.kind.is_seam() {
            has_seam_elem = true;
            let seam_s = elem_peak_xy.max(elem_peak_vm);
            if seam_s > peak_seam_stress {
                peak_seam_stress = seam_s;
            }
            let s_sf = (props.yield_xy_mpa * k_xy) / seam_s.max(1e-4);
            if s_sf < min_seam_sf {
                min_seam_sf = s_sf;
            }
            s_sf.min(local_z_sf)
        } else {
            bulk_xy_sf.min(local_z_sf)
        };

        if local_eff_sf < worst_sf {
            worst_sf = local_eff_sf;
            worst_road_kind = elem.kind;
        }
    }

    let mut nodal_vm = vec![0.0f64; n_nodes];
    let mut nodal_peak_vm = 0.0f64;
    for i in 0..n_nodes {
        if nodal_cnt[i] > 0 {
            let inv = 1.0 / f64::from(nodal_cnt[i]);
            let mut s = [0.0f64; 6];
            for (slot, &sv) in s.iter_mut().zip(nodal_sum[i].iter()) {
                *slot = sv * inv;
            }
            let vm = von_mises(s);
            nodal_vm[i] = vm;
            if vm > nodal_peak_vm {
                nodal_peak_vm = vm;
            }
        }
    }

    let xy_sf = min_xy_sf.min(999.0) as f32;
    let z_sf = min_z_sf.min(999.0) as f32;
    let seam_sf = if has_seam_elem {
        min_seam_sf.min(999.0) as f32
    } else {
        xy_sf
    };
    let req_sf = cfg.required_safety_factor.max(1.0);
    let seam_initiation_detected = has_seam_elem
        && (matches!(
            worst_road_kind,
            RoadVoxelKind::Seam | RoadVoxelKind::ScarfSeam
        ) || (seam_sf < xy_sf * 0.95 && seam_sf < req_sf));

    let passed = xy_sf >= req_sf && z_sf >= req_sf && seam_sf >= req_sf;

    let per_vertex_stress = build_tp_stress_field(
        &prob.grid,
        &nodal_vm,
        &elem_vm,
        &elem_inter,
        peak_vm.max(nodal_peak_vm) as f32,
        mesh,
        &prob.default_face,
    );

    let spool_tag = cfg
        .spool_override
        .as_ref()
        .map(|s| format!(", coupon={}", s.coupon_id))
        .unwrap_or_default();

    let provenance = format!(
        "Toolpath-exact rotated H8 FEA ({}, {}, {} elems, {} palette tensors, {} iters, res {:.2e}{})",
        material,
        cfg.orientation,
        prob.grid.elements.len(),
        palette.len(),
        pcg_iterations,
        residual,
        spool_tag
    );

    ToolpathFeaResult {
        element_count: prob.grid.elements.len(),
        dof_count: n_dofs,
        pcg_iterations,
        residual,
        max_deflection_mm: max_disp as f32,
        peak_von_mises_mpa: peak_vm as f32,
        peak_seam_stress_mpa: peak_seam_stress as f32,
        seam_safety_factor: seam_sf,
        xy_safety_factor: xy_sf,
        z_safety_factor: z_sf,
        worst_road_kind,
        seam_initiation_detected,
        per_vertex_stress,
        passed,
        provenance,
    }
}

fn solve_pcg_heterogeneous(
    elements: &[TpVoxelElem],
    palette: &[MaterialPaletteEntry],
    fixed_dofs: &[bool],
    rhs: &[f64],
    tol: f64,
    max_iters: usize,
) -> (Vec<f64>, usize, f64) {
    let n_dofs = rhs.len();
    if n_dofs == 0 || elements.is_empty() {
        return (vec![0.0; n_dofs], 0, 0.0);
    }

    let mut diag = vec![0.0f64; n_dofs];
    for elem in elements {
        let ke = &palette[elem.palette_idx].ke;
        for (a, &node) in elem.nodes.iter().enumerate() {
            let bg = 3 * node;
            let bl = 3 * a;
            diag[bg] += ke[bl][bl];
            diag[bg + 1] += ke[bl + 1][bl + 1];
            diag[bg + 2] += ke[bl + 2][bl + 2];
        }
    }

    let mut inv_diag = vec![0.0f64; n_dofs];
    let mut b = vec![0.0f64; n_dofs];
    let mut b_norm_sq = 0.0f64;
    for i in 0..n_dofs {
        if fixed_dofs[i] {
            inv_diag[i] = 0.0;
            b[i] = 0.0;
        } else {
            inv_diag[i] = if diag[i] > 1e-18 { 1.0 / diag[i] } else { 0.0 };
            b[i] = rhs[i];
            b_norm_sq += b[i] * b[i];
        }
    }

    let b_norm = b_norm_sq.sqrt();
    if b_norm < 1e-15 {
        return (vec![0.0; n_dofs], 0, 0.0);
    }

    let mut u = vec![0.0f64; n_dofs];
    let mut r = b;
    let mut z = vec![0.0f64; n_dofs];
    let mut p = vec![0.0f64; n_dofs];
    let mut ap = vec![0.0f64; n_dofs];

    let mut rz = 0.0f64;
    for i in 0..n_dofs {
        z[i] = inv_diag[i] * r[i];
        p[i] = z[i];
        rz += r[i] * z[i];
    }

    let mut iters = 0usize;
    let mut rel_res = 1.0f64;

    for iter in 1..=max_iters {
        iters = iter;
        ap.fill(0.0);
        for elem in elements {
            let ke = &palette[elem.palette_idx].ke;
            let mut xe = [0.0f64; 24];
            for (a, &node) in elem.nodes.iter().enumerate() {
                let base = 3 * node;
                xe[3 * a] = p[base];
                xe[3 * a + 1] = p[base + 1];
                xe[3 * a + 2] = p[base + 2];
            }
            for (a, &node) in elem.nodes.iter().enumerate() {
                let base = 3 * node;
                let row0 = &ke[3 * a];
                let row1 = &ke[3 * a + 1];
                let row2 = &ke[3 * a + 2];
                let mut y0 = 0.0;
                let mut y1 = 0.0;
                let mut y2 = 0.0;
                for k in 0..24 {
                    let xk = xe[k];
                    y0 += row0[k] * xk;
                    y1 += row1[k] * xk;
                    y2 += row2[k] * xk;
                }
                ap[base] += y0;
                ap[base + 1] += y1;
                ap[base + 2] += y2;
            }
        }
        for (yi, &fix) in ap.iter_mut().zip(fixed_dofs.iter()) {
            if fix {
                *yi = 0.0;
            }
        }

        let mut pap = 0.0f64;
        for i in 0..n_dofs {
            pap += p[i] * ap[i];
        }
        if pap <= 1e-30 {
            break;
        }
        let alpha = rz / pap;
        let mut r_norm_sq = 0.0f64;
        for i in 0..n_dofs {
            u[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
            r_norm_sq += r[i] * r[i];
        }
        rel_res = r_norm_sq.sqrt() / b_norm;
        if rel_res <= tol {
            break;
        }
        let mut rz_new = 0.0f64;
        for i in 0..n_dofs {
            z[i] = inv_diag[i] * r[i];
            rz_new += r[i] * z[i];
        }
        if rz.abs() <= 1e-30 {
            break;
        }
        let beta = rz_new / rz;
        for i in 0..n_dofs {
            p[i] = z[i] + beta * p[i];
        }
        rz = rz_new;
    }

    (u, iters, rel_res)
}

fn build_tp_stress_field(
    grid: &TpVoxelGrid,
    nodal_vm: &[f64],
    elem_vm: &[f64],
    elem_inter: &[f64],
    peak_mpa: f32,
    mesh: Option<&SceneMesh>,
    default_face: &str,
) -> StressField {
    let inv_peak = if peak_mpa > 1e-4 { 1.0 / peak_mpa } else { 0.0 };
    let cell_h = grid.hx.max(grid.hy).max(grid.hz) as f32;
    let min_sep = (cell_h * 2.2).max(2.5);

    let mut ranked: Vec<(usize, f64)> = elem_vm.iter().copied().enumerate().collect();
    ranked.sort_by(|a, b| b.1.total_cmp(&a.1));

    let mut zones: Vec<StressZone> = Vec::new();
    for (ei, evm) in ranked {
        if zones.len() >= 4 {
            break;
        }
        let c = grid.elements[ei].center;
        if zones.iter().any(|z| z.center.sub(c).len() < min_sep) {
            continue;
        }
        let z_ratio = if evm > 1e-6 {
            (elem_inter[ei] / evm).clamp(0.0, 1.0) as f32
        } else {
            0.0
        };
        let face_path = mesh
            .and_then(|m| {
                m.faces
                    .iter()
                    .filter(|f| !f.is_bought)
                    .min_by(|a, b| {
                        a.centroid
                            .sub(c)
                            .len_sq()
                            .total_cmp(&b.centroid.sub(c).len_sq())
                    })
                    .map(|f| f.path.clone())
            })
            .or_else(|| Some(default_face.to_string()));
        zones.push(StressZone {
            center: c,
            radius_mm: (cell_h * 1.5).max(1.8),
            stress_mpa: evm as f32,
            z_tension_ratio: z_ratio,
            face_path,
        });
    }

    let vertex_stress_01 = if let Some(m) = mesh {
        m.vertices
            .iter()
            .map(|v| {
                let s = sample_tp_nodal_vm(grid, nodal_vm, Vec3::from_array(v.pos)) as f32;
                (s * inv_peak).clamp(0.0, 1.0)
            })
            .collect()
    } else {
        nodal_vm
            .iter()
            .map(|&s| (s as f32 * inv_peak).clamp(0.0, 1.0))
            .collect()
    };

    StressField {
        vertex_stress_01,
        peak_mpa,
        zones,
    }
}

fn sample_tp_nodal_vm(grid: &TpVoxelGrid, nodal_vm: &[f64], p: Vec3) -> f64 {
    let fx = ((f64::from(p.x - grid.origin.x)) / grid.hx).clamp(0.0, grid.nx as f64);
    let fy = ((f64::from(p.y - grid.origin.y)) / grid.hy).clamp(0.0, grid.ny as f64);
    let fz = ((f64::from(p.z - grid.origin.z)) / grid.hz).clamp(0.0, grid.nz as f64);

    let ix = (fx.floor() as usize).min(grid.nx.saturating_sub(1));
    let iy = (fy.floor() as usize).min(grid.ny.saturating_sub(1));
    let iz = (fz.floor() as usize).min(grid.nz.saturating_sub(1));
    let tx = (fx - ix as f64).clamp(0.0, 1.0);
    let ty = (fy - iy as f64).clamp(0.0, 1.0);
    let tz = (fz - iz as f64).clamp(0.0, 1.0);

    let mut weighted = 0.0;
    let mut wsum = 0.0;
    for &(dx, dy, dz) in &H8_OFFSETS {
        if let Some(ni) = grid.compact_node(ix + dx, iy + dy, iz + dz) {
            let w = (if dx == 0 { 1.0 - tx } else { tx })
                * (if dy == 0 { 1.0 - ty } else { ty })
                * (if dz == 0 { 1.0 - tz } else { tz });
            weighted += w * nodal_vm[ni];
            wsum += w;
        }
    }
    if wsum > 1e-9 { weighted / wsum } else { 0.0 }
}

fn h8_b_matrix(hx: f64, hy: f64, hz: f64, xi: f64, eta: f64, zeta: f64) -> [[f64; 24]; 6] {
    let mut b = [[0.0f64; 24]; 6];
    let inv_4hx = 0.25 / hx;
    let inv_4hy = 0.25 / hy;
    let inv_4hz = 0.25 / hz;
    for (a, &(sx, sy, sz)) in H8_SIGNS.iter().enumerate() {
        let dndx = inv_4hx * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
        let dndy = inv_4hy * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
        let dndz = inv_4hz * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
        let col = 3 * a;
        b[0][col] = dndx;
        b[1][col + 1] = dndy;
        b[2][col + 2] = dndz;
        b[3][col + 1] = dndz;
        b[3][col + 2] = dndy;
        b[4][col] = dndz;
        b[4][col + 2] = dndx;
        b[5][col] = dndy;
        b[5][col + 1] = dndx;
    }
    b
}

fn mat6_mul_6x24(c: &[[f64; 6]; 6], b: &[[f64; 24]; 6]) -> [[f64; 24]; 6] {
    let mut out = [[0.0f64; 24]; 6];
    for (out_row, c_row) in out.iter_mut().zip(c.iter()) {
        for (col, slot) in out_row.iter_mut().enumerate() {
            let mut sum = 0.0;
            for (&cv, b_row) in c_row.iter().zip(b.iter()) {
                sum += cv * b_row[col];
            }
            *slot = sum;
        }
    }
    out
}

fn congruence_rt_c_r(r: &[[f64; 6]; 6], c: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    let mut cr = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            let mut s = 0.0;
            for k in 0..6 {
                s += c[i][k] * r[k][j];
            }
            cr[i][j] = s;
        }
    }
    let mut out = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in i..6 {
            let mut s = 0.0;
            for k in 0..6 {
                s += r[k][i] * cr[k][j];
            }
            out[i][j] = s;
            out[j][i] = s;
        }
    }
    out
}

/// Strain permutation matrix mapping world Voigt strain to layer-frame Voigt strain
/// `(in_plane_1, in_plane_2, build_axis)`.
fn orientation_strain_permutation(ori: PrintOrientation) -> [[f64; 6]; 6] {
    let mut p = [[0.0f64; 6]; 6];
    match ori {
        PrintOrientation::UprightZ => {
            for (i, row) in p.iter_mut().enumerate() {
                row[i] = 1.0;
            }
        }
        PrintOrientation::FlatOnSideX => {
            // layer (1, 2, 3) = world (y, z, x)
            // shears: 23->zx(4), 13->yx(5), 12->yz(3)
            p[0][1] = 1.0;
            p[1][2] = 1.0;
            p[2][0] = 1.0;
            p[3][4] = 1.0;
            p[4][5] = 1.0;
            p[5][3] = 1.0;
        }
        PrintOrientation::FlatOnSideY => {
            // layer (1, 2, 3) = world (x, z, y)
            // shears: 23->zy(3), 13->xy(5), 12->xz(4)
            p[0][0] = 1.0;
            p[1][2] = 1.0;
            p[2][1] = 1.0;
            p[3][3] = 1.0;
            p[4][5] = 1.0;
            p[5][4] = 1.0;
        }
    }
    p
}

fn invert_3x3(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    let c01 = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]);
    let c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    let c10 = -(m[0][1] * m[2][2] - m[0][2] * m[2][1]);
    let c11 = m[0][0] * m[2][2] - m[0][2] * m[2][0];
    let c12 = -(m[0][0] * m[2][1] - m[0][1] * m[2][0]);
    let c20 = m[0][1] * m[1][2] - m[0][2] * m[1][1];
    let c21 = -(m[0][0] * m[1][2] - m[0][2] * m[1][0]);
    let c22 = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    let det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    let inv = 1.0 / det;
    [
        [c00 * inv, c10 * inv, c20 * inv],
        [c01 * inv, c11 * inv, c21 * inv],
        [c02 * inv, c12 * inv, c22 * inv],
    ]
}

#[inline]
fn von_mises(s: [f64; 6]) -> f64 {
    let d01 = s[0] - s[1];
    let d12 = s[1] - s[2];
    let d20 = s[2] - s[0];
    let shear_sq = s[3] * s[3] + s[4] * s[4] + s[5] * s[5];
    (0.5 * (d01 * d01 + d12 * d12 + d20 * d20) + 3.0 * shear_sq).sqrt()
}

#[inline]
fn directional_stresses(s: [f64; 6], orientation: PrintOrientation) -> (f64, f64) {
    let b = orientation.build_axis_index();
    let (a1, a2) = orientation.in_plane_axes();
    let s1 = s[a1];
    let s2 = s[a2];
    let tau_in = s[3 + b];
    let sigma_inplane = (s1 * s1 - s1 * s2 + s2 * s2 + 3.0 * tau_in * tau_in)
        .max(0.0)
        .sqrt();
    let sigma_build_tens = s[b].max(0.0);
    let tau_inter1 = s[3 + a1];
    let tau_inter2 = s[3 + a2];
    let sigma_interlayer = (sigma_build_tens * sigma_build_tens
        + 1.5 * (tau_inter1 * tau_inter1 + tau_inter2 * tau_inter2))
        .sqrt();
    (sigma_inplane, sigma_interlayer)
}

fn keep_connected(
    nx: usize,
    ny: usize,
    nz: usize,
    active: &mut [bool],
    seeds: &[(usize, usize, usize)],
) {
    let mut visited = vec![false; nx * ny * nz];
    let mut q = VecDeque::new();
    for &(ix, iy, iz) in seeds {
        let ci = (iz * ny + iy) * nx + ix;
        if active[ci] && !visited[ci] {
            visited[ci] = true;
            q.push_back((ix, iy, iz));
        }
    }
    while let Some((ix, iy, iz)) = q.pop_front() {
        let nbrs = [
            (ix.wrapping_sub(1), iy, iz, ix > 0),
            (ix + 1, iy, iz, ix + 1 < nx),
            (ix, iy.wrapping_sub(1), iz, iy > 0),
            (ix, iy + 1, iz, iy + 1 < ny),
            (ix, iy, iz.wrapping_sub(1), iz > 0),
            (ix, iy, iz + 1, iz + 1 < nz),
        ];
        for (x, y, z, ok) in nbrs {
            if !ok {
                continue;
            }
            let ni = (z * ny + y) * nx + x;
            if active[ni] && !visited[ni] {
                visited[ni] = true;
                q.push_back((x, y, z));
            }
        }
    }
    for (a, v) in active.iter_mut().zip(visited.iter()) {
        *a = *a && *v;
    }
}

fn intersect_triangle_z_plane(a: Vec3, b: Vec3, c: Vec3, z: f32) -> Option<([f32; 2], [f32; 2])> {
    let pts = [a, b, c];
    let mut hits: [[f32; 2]; 2] = [[0.0; 2]; 2];
    let mut count = 0usize;
    for i in 0..3 {
        let p0 = pts[i];
        let p1 = pts[(i + 1) % 3];
        let d0 = p0.z - z;
        let d1 = p1.z - z;
        if (d0 <= 0.0 && d1 > 0.0) || (d1 <= 0.0 && d0 > 0.0) {
            let t = d0 / (d0 - d1);
            let x = p0.x + t * (p1.x - p0.x);
            let y = p0.y + t * (p1.y - p0.y);
            if count < 2 {
                hits[count] = [x, y];
                count += 1;
            }
        }
    }
    if count == 2 {
        Some((hits[0], hits[1]))
    } else {
        None
    }
}

// ============================================================================
// 2. Print Thermal Warpage & Inverse Pre-Warp Displacement Field
// ============================================================================

/// Material family for thermal warpage, glass-transition softening, creep, and S-N fatigue.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ThermalPolymerKind {
    Pla,
    Petg,
    Abs,
    Asa,
    Pc,
    Pa12Cf,
    Tpu95A,
    Aluminum6061,
}

impl From<FilamentKind> for ThermalPolymerKind {
    fn from(k: FilamentKind) -> Self {
        match k {
            FilamentKind::Pla => Self::Pla,
            FilamentKind::Petg => Self::Petg,
            FilamentKind::Asa => Self::Asa,
            FilamentKind::Pa12Cf => Self::Pa12Cf,
            FilamentKind::Aluminum6061 => Self::Aluminum6061,
        }
    }
}

/// Thermomechanical, glass-transition, creep, and Basquin S-N fatigue constants.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ThermalMaterialProps {
    /// Linear coefficient of thermal expansion `α` (1/K).
    pub alpha_per_k: f64,
    /// Glass transition temperature `Tg` (°C).
    pub tg_c: f32,
    /// Effective solidification / vitrification temperature for print warp (°C).
    pub t_solidify_c: f32,
    /// Residual cooling thermal-gradient factor accounting for viscoelastic stress relaxation.
    pub warp_relaxation_factor: f64,
    /// Room-temperature tensile modulus `E` (MPa).
    pub e_room_mpa: f64,
    /// Room-temperature yield strength `σ_y` (MPa).
    pub yield_room_mpa: f64,
    /// Ultimate tensile strength `σ_u` (MPa) for Goodman mean-stress fatigue correction.
    pub uts_room_mpa: f64,
    /// Rubbery-plateau stiffness fraction above `Tg`.
    pub rubbery_modulus_ratio: f64,
    /// Sigmoid glass-transition half-width (°C).
    pub tg_transition_width_c: f64,
    /// Findley/Norton creep coefficient `C` (deflection multiplier `1 + C * A(T) * t^n`).
    pub creep_coeff: f64,
    /// Findley/Norton creep time exponent `n`.
    pub creep_exp: f64,
    /// Basquin fatigue strength coefficient `σ_f'` (MPa) in `σ_a = σ_f' * (2 * N)^b`.
    pub fatigue_sigma_f_prime_mpa: f64,
    /// Basquin fatigue strength exponent `b` (`< 0`).
    pub fatigue_b: f64,
}

impl ThermalPolymerKind {
    pub fn from_material_str(raw: &str) -> Self {
        let up = raw.trim().to_ascii_uppercase();
        if up.contains("6061") || up.contains("ALUMIN") {
            Self::Aluminum6061
        } else if up.contains("TPU") {
            Self::Tpu95A
        } else if up.contains("PA12") || up.contains("NYLON") || up.contains("CF") {
            Self::Pa12Cf
        } else if up.contains("PC") || up.contains("POLYCARB") {
            Self::Pc
        } else if up.contains("ABS") {
            Self::Abs
        } else if up.contains("ASA") {
            Self::Asa
        } else if up.contains("PLA") {
            Self::Pla
        } else {
            Self::Petg
        }
    }

    pub const fn thermal_props(self) -> ThermalMaterialProps {
        match self {
            Self::Pla => ThermalMaterialProps {
                alpha_per_k: 68.0e-6,
                tg_c: 60.0,
                t_solidify_c: 60.0,
                warp_relaxation_factor: 0.22,
                e_room_mpa: 3100.0,
                yield_room_mpa: 58.0,
                uts_room_mpa: 62.0,
                rubbery_modulus_ratio: 0.05,
                tg_transition_width_c: 3.5,
                creep_coeff: 0.14,
                creep_exp: 0.055,
                fatigue_sigma_f_prime_mpa: 82.0,
                fatigue_b: -0.095,
            },
            Self::Petg => ThermalMaterialProps {
                alpha_per_k: 60.0e-6,
                tg_c: 80.0,
                t_solidify_c: 80.0,
                warp_relaxation_factor: 0.34,
                e_room_mpa: 2100.0,
                yield_room_mpa: 48.0,
                uts_room_mpa: 53.0,
                rubbery_modulus_ratio: 0.05,
                tg_transition_width_c: 3.5,
                creep_coeff: 0.18,
                creep_exp: 0.060,
                fatigue_sigma_f_prime_mpa: 68.0,
                fatigue_b: -0.088,
            },
            Self::Abs => ThermalMaterialProps {
                alpha_per_k: 90.0e-6,
                tg_c: 105.0,
                t_solidify_c: 105.0,
                warp_relaxation_factor: 0.62,
                e_room_mpa: 2150.0,
                yield_room_mpa: 43.0,
                uts_room_mpa: 46.0,
                rubbery_modulus_ratio: 0.05,
                tg_transition_width_c: 3.5,
                creep_coeff: 0.15,
                creep_exp: 0.050,
                fatigue_sigma_f_prime_mpa: 62.0,
                fatigue_b: -0.090,
            },
            Self::Asa => ThermalMaterialProps {
                alpha_per_k: 90.0e-6,
                tg_c: 100.0,
                t_solidify_c: 100.0,
                warp_relaxation_factor: 0.58,
                e_room_mpa: 2000.0,
                yield_room_mpa: 44.0,
                uts_room_mpa: 48.0,
                rubbery_modulus_ratio: 0.05,
                tg_transition_width_c: 3.5,
                creep_coeff: 0.15,
                creep_exp: 0.045,
                fatigue_sigma_f_prime_mpa: 64.0,
                fatigue_b: -0.088,
            },
            Self::Pc => ThermalMaterialProps {
                alpha_per_k: 70.0e-6,
                tg_c: 147.0,
                t_solidify_c: 147.0,
                warp_relaxation_factor: 0.65,
                e_room_mpa: 2350.0,
                yield_room_mpa: 62.0,
                uts_room_mpa: 68.0,
                rubbery_modulus_ratio: 0.06,
                tg_transition_width_c: 4.5,
                creep_coeff: 0.10,
                creep_exp: 0.040,
                fatigue_sigma_f_prime_mpa: 88.0,
                fatigue_b: -0.082,
            },
            Self::Pa12Cf => ThermalMaterialProps {
                alpha_per_k: 70.0e-6,
                tg_c: 145.0,
                t_solidify_c: 145.0,
                warp_relaxation_factor: 0.48,
                e_room_mpa: 6200.0,
                yield_room_mpa: 76.0,
                uts_room_mpa: 84.0,
                rubbery_modulus_ratio: 0.12,
                tg_transition_width_c: 5.5,
                creep_coeff: 0.11,
                creep_exp: 0.035,
                fatigue_sigma_f_prime_mpa: 112.0,
                fatigue_b: -0.078,
            },
            Self::Tpu95A => ThermalMaterialProps {
                alpha_per_k: 120.0e-6,
                tg_c: -30.0,
                t_solidify_c: 40.0,
                warp_relaxation_factor: 0.08,
                e_room_mpa: 31.5,
                yield_room_mpa: 14.0,
                uts_room_mpa: 36.0,
                rubbery_modulus_ratio: 0.15,
                tg_transition_width_c: 6.0,
                creep_coeff: 0.22,
                creep_exp: 0.065,
                fatigue_sigma_f_prime_mpa: 28.0,
                fatigue_b: -0.075,
            },
            Self::Aluminum6061 => ThermalMaterialProps {
                alpha_per_k: 23.6e-6,
                tg_c: 582.0,
                t_solidify_c: 25.0,
                warp_relaxation_factor: 0.0,
                e_room_mpa: 69_000.0,
                yield_room_mpa: 276.0,
                uts_room_mpa: 310.0,
                rubbery_modulus_ratio: 0.20,
                tg_transition_width_c: 25.0,
                creep_coeff: 0.0,
                creep_exp: 0.0,
                fatigue_sigma_f_prime_mpa: 520.0,
                fatigue_b: -0.092,
            },
        }
    }
}

/// Build-plate surface type controlling corner peel adhesion strength.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BedSurfaceKind {
    SmoothPei,
    TexturedPei,
    GlassWithAdhesive,
    Garolite,
}

impl BedSurfaceKind {
    /// Nominal interfacial peel adhesion strength (MPa) as a function of bed temperature.
    pub fn adhesion_strength_mpa(self, bed_temp_c: f32) -> f64 {
        let heated_bonus = if bed_temp_c >= 55.0 { 1.0 } else { 0.72 };
        let base = match self {
            Self::SmoothPei => 1.60,
            Self::TexturedPei => 1.30,
            Self::GlassWithAdhesive => 1.15,
            Self::Garolite => 1.45,
        };
        base * heated_bonus
    }
}

/// Configuration for [`simulate_print_warpage`].
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct WarpConfig {
    pub material: ThermalPolymerKind,
    pub chamber_temp_c: f32,
    pub bed_temp_c: f32,
    pub bed_surface: BedSurfaceKind,
    pub layer_height_mm: f32,
    pub max_warp_mm: f32,
    /// Optional explicit upper-to-lower layer thickness ratio `m = h_1 / h_2` (default `1.0`).
    pub layer_ratio_m: Option<f32>,
    /// Optional explicit upper-to-lower modulus ratio `n = E_1 / E_2` (default `0.85`).
    pub modulus_ratio_n: Option<f32>,
}

impl Default for WarpConfig {
    fn default() -> Self {
        Self {
            material: ThermalPolymerKind::Pla,
            chamber_temp_c: 25.0,
            bed_temp_c: 60.0,
            bed_surface: BedSurfaceKind::SmoothPei,
            layer_height_mm: 0.20,
            max_warp_mm: 0.25,
            layer_ratio_m: None,
            modulus_ratio_n: None,
        }
    }
}

/// Inverse pre-warp compensation displacement at a footprint XY position for `parts-fab`.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct WarpNodeDisplacement {
    pub pos_xy: [f32; 2],
    pub dz_comp_mm: f32,
    pub dx_comp_mm: f32,
    pub dy_comp_mm: f32,
}

/// Print thermal warpage, corner peel-risk, and inverse pre-warp report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WarpReport {
    pub material: ThermalPolymerKind,
    pub thermal_strain: f64,
    pub effective_delta_strain: f64,
    pub curvature_per_mm: f64,
    pub centroid_xy: [f32; 2],
    pub max_corner_lift_mm: f32,
    pub bow_mm: f32,
    pub peak_peel_stress_mpa: f32,
    pub bed_adhesion_mpa: f32,
    pub peel_risk_corners: Vec<[f32; 3]>,
    pub warp_passed: bool,
    pub inverse_prewarp_field: Vec<WarpNodeDisplacement>,
    pub summary: String,
}

impl WarpReport {
    /// Evaluate the predicted thermal warp displacement `[dx, dy, dz]` (mm) at any footprint
    /// coordinate `pos_xy`, matching the exact negated [`WarpNodeDisplacement`] compensation.
    pub fn predicted_warp_at(&self, pos_xy: [f32; 2]) -> [f32; 3] {
        let dx_c = f64::from(pos_xy[0] - self.centroid_xy[0]);
        let dy_c = f64::from(pos_xy[1] - self.centroid_xy[1]);
        let r2 = dx_c * dx_c + dy_c * dy_c;
        let dx_warp = -self.effective_delta_strain * dx_c;
        let dy_warp = -self.effective_delta_strain * dy_c;
        let dz_warp = 0.5 * self.curvature_per_mm * r2;
        [dx_warp as f32, dy_warp as f32, dz_warp as f32]
    }
}

/// Exact Timoshenko (1925) analytical bimetallic/layered thermal curvature `κ` (1/mm):
/// `κ = (6 * Δε * (1 + m)^2) / (h * (3 * (1 + m)^2 + (1 + m * n) * (m^2 + 1 / (m * n))))`.
pub fn timoshenko_bimetallic_curvature(
    delta_strain: f64,
    h_total_mm: f64,
    thickness_ratio_m: f64,
    modulus_ratio_n: f64,
) -> f64 {
    let m = thickness_ratio_m.max(1e-6);
    let n = modulus_ratio_n.max(1e-6);
    let h = h_total_mm.max(1e-6);
    let one_plus_m = 1.0 + m;
    let one_plus_m_sq = one_plus_m * one_plus_m;
    let denom = h * (3.0 * one_plus_m_sq + (1.0 + m * n) * (m * m + 1.0 / (m * n)));
    (6.0 * delta_strain * one_plus_m_sq) / denom
}

/// Simulate layer-by-layer cooling thermal warpage, corner peel risk against bed adhesion,
/// and exact inverse pre-warp compensation field for `mesh`.
pub fn simulate_print_warpage(mesh: &SceneMesh, cfg: &WarpConfig) -> WarpReport {
    let tp = cfg.material.thermal_props();
    let delta_t = f64::from((tp.t_solidify_c - cfg.chamber_temp_c).max(0.0));
    let thermal_strain = tp.alpha_per_k * delta_t;
    let effective_delta_strain = thermal_strain * tp.warp_relaxation_factor;

    // Collect footprint vertices from printed parts (fallback to all vertices)
    let printed_ids: Vec<u32> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .map(|p| p.part_id)
        .collect();
    let filter_printed = !printed_ids.is_empty();

    let mut bounds = Aabb::EMPTY;
    for v in &mesh.vertices {
        if !filter_printed || printed_ids.contains(&v.part_id) {
            bounds.include_point(Vec3::from_array(v.pos));
        }
    }
    if !bounds.is_valid() {
        bounds = mesh.bounds;
    }

    let sz = bounds.size();
    let h_part = f64::from(sz.z.max(cfg.layer_height_mm.max(0.4)));
    let m = f64::from(cfg.layer_ratio_m.unwrap_or(1.0)).max(0.05);
    let n = f64::from(cfg.modulus_ratio_n.unwrap_or(0.85)).max(0.05);
    let curvature = timoshenko_bimetallic_curvature(effective_delta_strain, h_part, m, n);

    let min_z = bounds.min.z;
    let z_tol = (cfg.layer_height_mm * 2.5).max(0.5);
    let bottom_pts: Vec<(f64, f64)> = mesh
        .vertices
        .iter()
        .filter(|v| {
            (!filter_printed || printed_ids.contains(&v.part_id)) && v.pos[2] <= min_z + z_tol
        })
        .map(|v| (f64::from(v.pos[0]), f64::from(v.pos[1])))
        .collect();
    let hull = convex_hull_2d(bottom_pts);

    let footprint_corners: Vec<(f64, f64)> = if hull.len() >= 3 {
        hull
    } else {
        vec![
            (f64::from(bounds.min.x), f64::from(bounds.min.y)),
            (f64::from(bounds.max.x), f64::from(bounds.min.y)),
            (f64::from(bounds.max.x), f64::from(bounds.max.y)),
            (f64::from(bounds.min.x), f64::from(bounds.max.y)),
        ]
    };

    // Footprint centroid
    let (cx, cy) = {
        let n_c = footprint_corners.len().max(1) as f64;
        let sx: f64 = footprint_corners.iter().map(|p| p.0).sum();
        let sy: f64 = footprint_corners.iter().map(|p| p.1).sum();
        (sx / n_c, sy / n_c)
    };

    let bed_adhesion_mpa = cfg.bed_surface.adhesion_strength_mpa(cfg.bed_temp_c);
    // Physically, bed-interface peel stress is driven by the active cooling boundary layer
    // (`h_eff = h_part.min(10.0)` mm): upper layers printed minutes later relax without adding
    // monolithic bending moment directly into the build-plate interface.
    let h_eff = h_part.min(10.0);
    // Effective flexural moment per unit width induced by cooling curvature (0.25 shell/infill factor)
    let m_th = 0.25 * tp.e_room_mpa * (h_eff.powi(3) / 12.0) * curvature;
    let l_peel = h_eff.clamp(4.0, 8.0);
    let base_peel_mpa = (6.0 * m_th) / (l_peel * l_peel);

    let mut max_corner_lift = 0.0f64;
    let mut peak_peel_mpa = 0.0f64;
    let mut peel_risk_corners: Vec<[f32; 3]> = Vec::new();
    let n_hull = footprint_corners.len();

    for i in 0..n_hull {
        let prev = footprint_corners[(i + n_hull - 1) % n_hull];
        let cur = footprint_corners[i];
        let next = footprint_corners[(i + 1) % n_hull];

        let r2 = (cur.0 - cx).powi(2) + (cur.1 - cy).powi(2);
        let lift = 0.5 * curvature * r2;
        if lift > max_corner_lift {
            max_corner_lift = lift;
        }

        // Sharp corners amplify peel stress relative to smooth curved edges
        let v1 = (cur.0 - prev.0, cur.1 - prev.1);
        let v2 = (next.0 - cur.0, next.1 - cur.1);
        let l1 = v1.0.hypot(v1.1).max(1e-6);
        let l2 = v2.0.hypot(v2.1).max(1e-6);
        let cos_turn = ((v1.0 * v2.0 + v1.1 * v2.1) / (l1 * l2)).clamp(-1.0, 1.0);
        let turn_angle = cos_turn.acos(); // 0 = straight, pi/2 = 90° sharp corner
        let k_corner = 0.75 + 0.50 * (turn_angle / (0.5 * PI)).clamp(0.0, 1.5);
        let corner_peel = base_peel_mpa * k_corner;
        if corner_peel > peak_peel_mpa {
            peak_peel_mpa = corner_peel;
        }
        if corner_peel > bed_adhesion_mpa || lift > f64::from(cfg.max_warp_mm) {
            peel_risk_corners.push([cur.0 as f32, cur.1 as f32, min_z]);
        }
    }

    let longest_span = f64::from(sz.x.max(sz.y));
    let bow_mm = (curvature * longest_span * longest_span / 8.0) as f32;
    let max_corner_lift_mm = max_corner_lift as f32;
    let warp_passed = max_corner_lift_mm <= cfg.max_warp_mm && peak_peel_mpa <= bed_adhesion_mpa;

    // Build exact inverse pre-warp compensation field on a 7×7 grid + every footprint hull corner
    let mut inverse_prewarp_field = Vec::with_capacity(49 + footprint_corners.len());
    let grid_n = 7usize;
    for iy in 0..grid_n {
        let fy = iy as f64 / (grid_n - 1) as f64;
        let y = f64::from(bounds.min.y) + fy * f64::from(sz.y);
        for ix in 0..grid_n {
            let fx = ix as f64 / (grid_n - 1) as f64;
            let x = f64::from(bounds.min.x) + fx * f64::from(sz.x);
            inverse_prewarp_field.push(make_prewarp_node(
                x,
                y,
                cx,
                cy,
                effective_delta_strain,
                curvature,
            ));
        }
    }
    for &(x, y) in &footprint_corners {
        inverse_prewarp_field.push(make_prewarp_node(
            x,
            y,
            cx,
            cy,
            effective_delta_strain,
            curvature,
        ));
    }

    let summary = format!(
        "Thermal warp ({:?}, chamber {:.0}°C, bed {:.0}°C): κ={:.3e} /mm, max corner lift {:.3} mm (limit {:.2} mm), bow {:.3} mm, peel {:.2}/{:.2} MPa, {} peel-risk corners ({}).",
        cfg.material,
        cfg.chamber_temp_c,
        cfg.bed_temp_c,
        curvature,
        max_corner_lift_mm,
        cfg.max_warp_mm,
        bow_mm,
        peak_peel_mpa,
        bed_adhesion_mpa,
        peel_risk_corners.len(),
        if warp_passed { "PASS" } else { "FAIL" }
    );

    WarpReport {
        material: cfg.material,
        thermal_strain,
        effective_delta_strain,
        curvature_per_mm: curvature,
        centroid_xy: [cx as f32, cy as f32],
        max_corner_lift_mm,
        bow_mm,
        peak_peel_stress_mpa: peak_peel_mpa as f32,
        bed_adhesion_mpa: bed_adhesion_mpa as f32,
        peel_risk_corners,
        warp_passed,
        inverse_prewarp_field,
        summary,
    }
}

fn make_prewarp_node(
    x: f64,
    y: f64,
    cx: f64,
    cy: f64,
    eff_strain: f64,
    curvature: f64,
) -> WarpNodeDisplacement {
    let dx_c = x - cx;
    let dy_c = y - cy;
    let r2 = dx_c * dx_c + dy_c * dy_c;
    // Exact negated thermal displacement: warp is (-eps*dx, -eps*dy, +0.5*kappa*r^2)
    WarpNodeDisplacement {
        pos_xy: [x as f32, y as f32],
        dx_comp_mm: (eff_strain * dx_c) as f32,
        dy_comp_mm: (eff_strain * dy_c) as f32,
        dz_comp_mm: (-0.5 * curvature * r2) as f32,
    }
}

fn convex_hull_2d(mut pts: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    pts.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
    pts.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-5 && (a.1 - b.1).abs() < 1e-5);
    if pts.len() <= 2 {
        return pts;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| -> f64 {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 1e-9 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<(f64, f64)> = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 1e-9 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

// ============================================================================
// 3. Thermal Softening (`Tg`), Findley/Norton Creep & Basquin S-N Cyclic Fatigue
// ============================================================================

/// Configuration for [`evaluate_thermal_creep_fatigue`].
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ThermalCreepFatigueConfig {
    pub material: ThermalPolymerKind,
    pub ambient_c: f32,
    pub duration_hours: f32,
    /// Alternating stress amplitude `σ_a` (MPa) in Basquin's equation `σ_a = σ_f' * (2 * N)^b`.
    pub cyclic_stress_amplitude_mpa: f32,
    /// Optional mean tensile stress `σ_m` (MPa) for Goodman mean-stress correction (`0.0` = fully reversed `R = -1`).
    pub mean_stress_mpa: f32,
    pub target_cycles: u64,
    pub required_safety_factor: f32,
    pub max_creep_multiplier: f32,
    pub min_stiffness_retention: f32,
}

impl Default for ThermalCreepFatigueConfig {
    fn default() -> Self {
        Self {
            material: ThermalPolymerKind::Petg,
            ambient_c: 25.0,
            duration_hours: 1000.0,
            cyclic_stress_amplitude_mpa: 12.0,
            mean_stress_mpa: 0.0,
            target_cycles: 50_000,
            required_safety_factor: 1.5,
            max_creep_multiplier: 2.0,
            min_stiffness_retention: 0.70,
        }
    }
}

/// Combined glass-transition softening, creep multiplier, and Basquin S-N cyclic fatigue verdict.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalCreepFatigueReport {
    pub material: ThermalPolymerKind,
    pub ambient_c: f32,
    pub tg_c: f32,
    pub stiffness_retention: f32,
    pub yield_retention: f32,
    pub effective_modulus_mpa: f32,
    pub effective_yield_mpa: f32,
    pub tg_guard_passed: bool,
    pub creep_deflection_multiplier: f32,
    pub creep_passed: bool,
    pub fatigue_allowable_mpa: f32,
    pub fatigue_cycles_to_failure: f64,
    pub fatigue_sf_at_target_cycles: f32,
    pub fatigue_passed: bool,
    pub passed: bool,
    pub summary: String,
}

/// Evaluate sigmoid glass-transition stiffness retention ratio `E(T) / E_room` around `Tg`.
pub fn tg_stiffness_retention(material: ThermalPolymerKind, ambient_c: f32) -> f32 {
    let tp = material.thermal_props();
    let t = f64::from(ambient_c);
    match material {
        // TPU 95A has Tg = -30°C and operates in its rubbery plateau between -25°C and +80°C;
        // above ~85°C thermal softening drops its modulus, below -30°C it stiffens toward glassy state.
        ThermalPolymerKind::Tpu95A => {
            let t_soft = 88.0;
            let soften = tp.rubbery_modulus_ratio
                + (1.0 - tp.rubbery_modulus_ratio) / (1.0 + ((t - t_soft) / 6.0).exp());
            let glass_boost = 1.0 + 3.0 / (1.0 + ((t - f64::from(tp.tg_c)) / 4.0).exp());
            (soften * glass_boost) as f32
        }
        ThermalPolymerKind::Aluminum6061 => {
            let r = tp.rubbery_modulus_ratio
                + (1.0 - tp.rubbery_modulus_ratio) / (1.0 + ((t - 320.0) / 35.0).exp());
            r.clamp(0.05, 1.0) as f32
        }
        _ => {
            let x = (t - f64::from(tp.tg_c)) / tp.tg_transition_width_c;
            let sig = 1.0 / (1.0 + x.exp());
            let r = tp.rubbery_modulus_ratio + (1.0 - tp.rubbery_modulus_ratio) * sig;
            r.clamp(tp.rubbery_modulus_ratio, 1.0) as f32
        }
    }
}

/// Basquin S-N allowable stress amplitude `σ_a(N) = σ_f' * (2 * N)^b` (MPa).
pub fn basquin_allowable_stress_mpa(cycles: u64, sigma_f_prime_mpa: f64, b_exp: f64) -> f64 {
    let n = (cycles.max(1) as f64) * 2.0;
    sigma_f_prime_mpa * n.powf(b_exp)
}

/// Basquin S-N cycles to failure `N_f = 0.5 * (σ_a / σ_f')^(1 / b)`.
pub fn basquin_cycles_to_failure(
    stress_amplitude_mpa: f64,
    sigma_f_prime_mpa: f64,
    b_exp: f64,
) -> f64 {
    if stress_amplitude_mpa <= 1e-9 || sigma_f_prime_mpa <= 1e-9 || b_exp >= -1e-9 {
        return 1e12;
    }
    let ratio = (stress_amplitude_mpa / sigma_f_prime_mpa).max(1e-9);
    let nf = 0.5 * ratio.powf(1.0 / b_exp);
    nf.clamp(0.5, 1e12)
}

/// Evaluate combined `Tg` glass-transition softening, Findley/Norton power-law creep
/// deflection multiplier, and Basquin S-N cyclic fatigue life.
pub fn evaluate_thermal_creep_fatigue(
    cfg: &ThermalCreepFatigueConfig,
) -> ThermalCreepFatigueReport {
    let tp = cfg.material.thermal_props();
    let stiffness_retention = tg_stiffness_retention(cfg.material, cfg.ambient_c);
    let yield_retention = match cfg.material {
        ThermalPolymerKind::Tpu95A => stiffness_retention.min(1.0),
        _ => stiffness_retention,
    };

    // Thermal acceleration of Findley/Norton creep as ambient approaches Tg
    let t_hrs = f64::from(cfg.duration_hours.max(0.0));
    let creep_mult = if t_hrs <= 1e-9 || tp.creep_coeff <= 1e-9 {
        1.0
    } else {
        let thermal_accel = match cfg.material {
            ThermalPolymerKind::Tpu95A | ThermalPolymerKind::Aluminum6061 => {
                ((f64::from(cfg.ambient_c) - 23.0).max(0.0) / 80.0).exp()
            }
            _ => {
                let span = (f64::from(tp.tg_c) - 23.0).max(15.0);
                let frac = ((f64::from(cfg.ambient_c) - 23.0).max(0.0) / span).min(1.5);
                (1.15 * frac).exp()
            }
        };
        1.0 + tp.creep_coeff * thermal_accel * t_hrs.powf(tp.creep_exp)
    };

    let eff_modulus = (tp.e_room_mpa * f64::from(stiffness_retention)) / creep_mult;
    let eff_yield = tp.yield_room_mpa * f64::from(yield_retention);

    let tg_guard_passed = match cfg.material {
        ThermalPolymerKind::Tpu95A => {
            (-25.0..=80.0).contains(&cfg.ambient_c)
                && stiffness_retention >= cfg.min_stiffness_retention
        }
        ThermalPolymerKind::Aluminum6061 => {
            cfg.ambient_c <= 220.0 && stiffness_retention >= cfg.min_stiffness_retention
        }
        _ => cfg.ambient_c <= tp.tg_c - 5.0 && stiffness_retention >= cfg.min_stiffness_retention,
    };

    let creep_passed = (creep_mult as f32) <= cfg.max_creep_multiplier;

    // Basquin S-N cyclic fatigue (scaled by thermal yield retention & optional Goodman mean stress)
    let sigma_f_eff = tp.fatigue_sigma_f_prime_mpa * f64::from(yield_retention);
    let uts_eff = (tp.uts_room_mpa * f64::from(yield_retention)).max(1.0);
    let sigma_a = f64::from(cfg.cyclic_stress_amplitude_mpa.max(0.0));
    let sigma_m = f64::from(cfg.mean_stress_mpa.max(0.0));
    let goodman_denom = (1.0 - sigma_m / uts_eff).clamp(0.05, 1.0);
    let sigma_a_eq = sigma_a / goodman_denom;

    let fatigue_allowable =
        basquin_allowable_stress_mpa(cfg.target_cycles.max(1), sigma_f_eff, tp.fatigue_b);
    let fatigue_cycles_to_failure =
        basquin_cycles_to_failure(sigma_a_eq, sigma_f_eff, tp.fatigue_b);
    let fatigue_sf = if sigma_a_eq > 1e-6 {
        (fatigue_allowable / sigma_a_eq).min(999.0)
    } else {
        999.0
    };
    let fatigue_passed = fatigue_cycles_to_failure >= cfg.target_cycles as f64
        && (fatigue_sf as f32) >= cfg.required_safety_factor;

    let passed = tg_guard_passed && creep_passed && fatigue_passed;
    let summary = format!(
        "Thermal/Creep/Fatigue ({:?} @ {:.1}°C, Tg {:.0}°C): E_ret={:.1}%, creep={:.2}× @ {:.0}h, N_f={:.0} cycles (target {}, SF={:.2}×) -> {}.",
        cfg.material,
        cfg.ambient_c,
        tp.tg_c,
        stiffness_retention * 100.0,
        creep_mult,
        cfg.duration_hours,
        fatigue_cycles_to_failure,
        cfg.target_cycles,
        fatigue_sf,
        if passed { "PASS" } else { "FAIL" }
    );

    ThermalCreepFatigueReport {
        material: cfg.material,
        ambient_c: cfg.ambient_c,
        tg_c: tp.tg_c,
        stiffness_retention,
        yield_retention,
        effective_modulus_mpa: eff_modulus as f32,
        effective_yield_mpa: eff_yield as f32,
        tg_guard_passed,
        creep_deflection_multiplier: creep_mult as f32,
        creep_passed,
        fatigue_allowable_mpa: fatigue_allowable as f32,
        fatigue_cycles_to_failure,
        fatigue_sf_at_target_cycles: fatigue_sf as f32,
        fatigue_passed,
        passed,
        summary,
    }
}
