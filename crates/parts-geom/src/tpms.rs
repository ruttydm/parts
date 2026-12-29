//! Field-driven, stress-graded Triply Periodic Minimal Surface (TPMS) implicit lattice generator.
//!
//! Features:
//! - Exact implicit evaluators for **Gyroid**, **Schwarz-P**, and **Diamond** sheet-TPMS families.
//! - Smooth Inverse-Distance-Weighted (IDW) density grading from FEA [`StressFieldSample`]s so
//!   high-stress load paths get thick structural walls while low-stress interiors stay ultra-light.
//! - Optional conformal outer shell skin (`skin_thickness_mm`) fused seamlessly with the interior
//!   TPMS lattice and clipped against an enclosing `Aabb` or arbitrary solid [`MeshBvh`].
//! - Crack-free, topologically consistent 6-tetrahedra Kuhn **Marching Tetrahedra** producing a
//!   welded, indexed, watertight manifold [`SceneMesh`] with smooth vertex normals and
//!   `SurfaceKind::Freeform`.

use crate::bvh::MeshBvh;
use crate::{
    Aabb, DiffTag, EdgeSegment, FaceMeta, PartInstance, PartKind, SceneMesh, SurfaceKind, Vec3,
    Vertex,
};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f32::consts::TAU;

// ============================================================================
// Public Types
// ============================================================================

/// Triply Periodic Minimal Surface (TPMS) implicit family.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TpmsKind {
    Gyroid,
    SchwarzP,
    Diamond,
}

/// Parametric specification for a stress-graded TPMS lattice.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TpmsSpec {
    pub kind: TpmsKind,
    pub cell_size_mm: f32,
    pub min_density: f32,
    pub max_density: f32,
    pub skin_thickness_mm: f32,
    pub resolution_mm: f32,
}

/// Spatial FEA stress probe used to drive local TPMS relative density (`0.0..1.0`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StressFieldSample {
    pub pos: Vec3,
    pub normalized_stress: f32,
}

/// Quality, density, mass-saving, and topological watertightness report for a TPMS mesh.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TpmsLatticeReport {
    pub kind: TpmsKind,
    pub solid_fraction: f32,
    pub min_strut_mm: f32,
    pub triangle_count: usize,
    pub mass_saving_pct: f32,
    pub watertight_boundary_edges: usize,
    pub is_manifold: bool,
}

// ============================================================================
// Exact TPMS Implicit Math & Stress-Field Density Grading
// ============================================================================

/// Evaluate the exact implicit TPMS scalar function `f(p)` for the given `kind` and `cell_size_mm`.
#[inline]
pub fn eval_tpms(kind: TpmsKind, p: Vec3, cell_size_mm: f32) -> f32 {
    let k = TAU / cell_size_mm.max(0.5);
    let kx = k * p.x;
    let ky = k * p.y;
    let kz = k * p.z;
    let (sx, cx) = kx.sin_cos();
    let (sy, cy) = ky.sin_cos();
    let (sz, cz) = kz.sin_cos();

    match kind {
        TpmsKind::Gyroid => sx * cy + sy * cz + sz * cx,
        TpmsKind::SchwarzP => cx + cy + cz,
        TpmsKind::Diamond => sx * sy * sz + sx * cy * cz + cx * sy * cz + cx * cy * sz,
    }
}

/// Calibrated sheet-TPMS iso-threshold `t(rho)` so the solid domain `|f(p)| <= t` closely matches
/// the requested relative density `rho in (0, 1)`.
#[inline]
fn sheet_threshold_for_density(kind: TpmsKind, density: f32) -> f32 {
    let rho = density.clamp(0.05, 0.92);
    match kind {
        // Gyroid range [-1.5, 1.5], near-linear CDF on [0.05, 0.85]
        TpmsKind::Gyroid => 1.50 * rho,
        // Schwarz-P range [-3.0, 3.0], slight quadratic tail correction at higher density
        TpmsKind::SchwarzP => 1.68 * rho + 0.52 * rho * rho,
        // Diamond range [-1.414, 1.414], smooth cubic/quadratic fit to |f| CDF
        TpmsKind::Diamond => 0.88 * rho + 0.42 * rho * rho,
    }
}

/// Approximate `|∇f| / k` near `f = 0` for converting implicit level-set units to physical mm.
#[inline]
fn grad_factor_for_kind(kind: TpmsKind) -> f32 {
    match kind {
        TpmsKind::Gyroid => 1.22,
        TpmsKind::SchwarzP => 1.41,
        TpmsKind::Diamond => 1.15,
    }
}

/// Interpolate target local relative density in `[spec.min_density, spec.max_density]` at `p`
/// via smooth Inverse-Distance-Weighting (IDW) over `stress_samples`.
pub fn eval_local_density(p: Vec3, spec: &TpmsSpec, stress_samples: &[StressFieldSample]) -> f32 {
    let lo = spec.min_density.clamp(0.05, 0.92);
    let hi = spec.max_density.clamp(lo, 0.95);
    if stress_samples.is_empty() || (hi - lo).abs() < 1e-5 {
        return 0.5 * (lo + hi);
    }
    let eps = (0.15 * spec.cell_size_mm.max(1.0)).powi(2);
    let mut w_sum = 0.0f32;
    let mut s_sum = 0.0f32;
    for sample in stress_samples {
        let d2 = p.sub(sample.pos).len_sq();
        // Cubic inverse-distance weighting yields crisp local reinforcement around load hotspots
        let w = 1.0 / (d2 + eps).powf(1.5);
        w_sum += w;
        s_sum += w * sample.normalized_stress.clamp(0.0, 1.0);
    }
    let s = if w_sum > 1e-12 {
        (s_sum / w_sum).clamp(0.0, 1.0)
    } else {
        0.5
    };
    lo + s * (hi - lo)
}

/// Signed distance to an axis-aligned box (`< 0` strictly inside, `0` on boundary, `> 0` outside).
#[inline]
fn box_sdf(p: Vec3, b: Aabb) -> f32 {
    let dx = (b.min.x - p.x).max(p.x - b.max.x);
    let dy = (b.min.y - p.y).max(p.y - b.max.y);
    let dz = (b.min.z - p.z).max(p.z - b.max.z);
    let outside = dx.max(0.0).hypot(dy.max(0.0)).hypot(dz.max(0.0));
    let inside = dx.max(dy).max(dz).min(0.0);
    outside + inside
}

fn dirs_14() -> [Vec3; 14] {
    let d = 1.0 / 3.0f32.sqrt();
    [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(0.0, 0.0, -1.0),
        Vec3::new(d, d, d),
        Vec3::new(d, d, -d),
        Vec3::new(d, -d, d),
        Vec3::new(d, -d, -d),
        Vec3::new(-d, d, d),
        Vec3::new(-d, d, -d),
        Vec3::new(-d, -d, d),
        Vec3::new(-d, -d, -d),
    ]
}

fn bvh_domain_sdf(p: Vec3, bvh: &MeshBvh, skin_search: f32) -> f32 {
    let b = bvh.bounds();
    let b_dist = box_sdf(p, b);
    if b_dist > skin_search {
        return b_dist;
    }
    let inside = bvh.point_inside(p);
    let pad = Vec3::new(skin_search, skin_search, skin_search);
    if bvh
        .query_aabb(Aabb {
            min: p.sub(pad),
            max: p.add(pad),
        })
        .is_empty()
    {
        return if inside { -skin_search } else { skin_search };
    }
    let probe = skin_search * 1.4;
    let mut best = skin_search;
    for dir in dirs_14() {
        if let Some(hit) = bvh.ray_cast(p, dir, 1e-5, probe) {
            if hit.t < best {
                best = hit.t;
            }
            let n = hit.normal.normalize();
            for sgn in [-1.0f32, 1.0f32] {
                if let Some(nh) = bvh.ray_cast(p, n.scale(sgn), 1e-5, best)
                    && nh.t < best
                {
                    best = nh.t;
                }
            }
        }
    }
    if inside { -best } else { best }
}

/// Evaluate the combined signed implicit field `phi(p)` (`<= 0` solid, `> 0` air) of the
/// stress-graded sheet-TPMS lattice intersected with the enclosing domain and optional outer skin.
pub fn eval_tpms_field(
    p: Vec3,
    bounds: Aabb,
    spec: &TpmsSpec,
    stress_samples: &[StressFieldSample],
    enclosing_solid: Option<&MeshBvh>,
) -> f32 {
    let skin = spec.skin_thickness_mm.max(0.0);
    let d_dom = if let Some(bvh) = enclosing_solid {
        if bvh.is_empty() {
            box_sdf(p, bounds)
        } else {
            bvh_domain_sdf(p, bvh, (skin + spec.resolution_mm * 2.0).max(2.0))
        }
    } else {
        box_sdf(p, bounds)
    };

    if d_dom > spec.resolution_mm * 2.5 {
        return d_dom;
    }

    let rho = eval_local_density(p, spec, stress_samples);
    let t = sheet_threshold_for_density(spec.kind, rho);
    let f_val = eval_tpms(spec.kind, p, spec.cell_size_mm);

    let k = TAU / spec.cell_size_mm.max(0.5);
    let to_mm = 1.0 / (k * grad_factor_for_kind(spec.kind));
    let d_tpms = (f_val.abs() - t) * to_mm;

    if skin > 1e-4 {
        // Inside domain (`d_dom <= 0`), solid if within conformal skin (`d_dom >= -skin`) OR TPMS strut (`d_tpms <= 0`)
        let d_skin_inner = -(d_dom + skin);
        d_dom.max(d_tpms.min(d_skin_inner))
    } else {
        d_dom.max(d_tpms)
    }
}

// ============================================================================
// Crack-Free 6-Tetrahedra Kuhn Marching Tetrahedra Engine
// ============================================================================

/// The 6 Kuhn simplices partitioning a unit cube with consistent diagonals across all 6 faces.
/// Corner index `c = dx + 2*dy + 4*dz`.
const KUHN_TETS: [[usize; 4]; 6] = [
    [0, 1, 3, 7],
    [0, 1, 5, 7],
    [0, 2, 3, 7],
    [0, 2, 6, 7],
    [0, 4, 5, 7],
    [0, 4, 6, 7],
];

/// Generate a stress-graded TPMS implicit lattice as a welded, indexed, watertight [`SceneMesh`]
/// together with a quantitative [`TpmsLatticeReport`].
pub fn generate_tpms_lattice_mesh(
    bounds: Aabb,
    spec: &TpmsSpec,
    stress_samples: &[StressFieldSample],
    enclosing_solid: Option<&MeshBvh>,
    name: &str,
) -> (SceneMesh, TpmsLatticeReport) {
    let eff_bounds = if let Some(bvh) = enclosing_solid {
        if !bvh.is_empty() {
            bvh.bounds()
        } else {
            bounds
        }
    } else {
        bounds
    };

    let sz = eff_bounds.size();
    let mut step = spec.resolution_mm.max(0.25);
    // Keep grid memory/runtime bounded for large boxes while respecting fine resolution for small boxes
    let max_span = sz.x.max(sz.y).max(sz.z).max(1.0);
    if max_span / step > 96.0 {
        step = max_span / 96.0;
    }

    // Pad by 1 full exterior voxel layer on every side so every outer grid node has `phi > 0`
    // (guarantees closed zero-boundary-edge isosurface with zero mesh leaks!).
    let nx = ((sz.x / step).ceil() as usize).max(2) + 2;
    let ny = ((sz.y / step).ceil() as usize).max(2) + 2;
    let nz = ((sz.z / step).ceil() as usize).max(2) + 2;

    let origin = Vec3::new(
        eff_bounds.min.x - step,
        eff_bounds.min.y - step,
        eff_bounds.min.z - step,
    );
    let dx = (sz.x + 2.0 * step) / nx as f32;
    let dy = (sz.y + 2.0 * step) / ny as f32;
    let dz = (sz.z + 2.0 * step) / nz as f32;

    let sx = nx + 1;
    let sy = ny + 1;
    let sz_n = nz + 1;
    let total_nodes = sx * sy * sz_n;

    let node_idx = |ix: usize, iy: usize, iz: usize| -> usize { (iz * sy + iy) * sx + ix };

    let mut positions = Vec::with_capacity(total_nodes);
    let mut values = Vec::with_capacity(total_nodes);
    let mut domain_samples = 0usize;
    let mut solid_samples = 0usize;

    for iz in 0..sz_n {
        let z = origin.z + iz as f32 * dz;
        for iy in 0..sy {
            let y = origin.y + iy as f32 * dy;
            for ix in 0..sx {
                let x = origin.x + ix as f32 * dx;
                let p = Vec3::new(x, y, z);
                positions.push(p);

                // Strictly force outer padding shell to positive air so isosurface is always closed
                let val = if ix == 0 || ix == nx || iy == 0 || iy == ny || iz == 0 || iz == nz {
                    step
                } else {
                    let v = eval_tpms_field(p, eff_bounds, spec, stress_samples, enclosing_solid);
                    if box_sdf(p, eff_bounds) <= 0.0
                        && enclosing_solid.is_none_or(|b| b.is_empty() || b.point_inside(p))
                    {
                        domain_samples += 1;
                        if v <= 0.0 {
                            solid_samples += 1;
                        }
                    }
                    // Simulation of Simplicity: perturb exact zero to tiny positive so every grid
                    // vertex is strictly classified inside (<0) or outside (>0) without degeneracies
                    if v.abs() < 1e-7 { 1e-7 } else { v }
                };
                values.push(val);
            }
        }
    }

    // Clamp edge interpolation away from exact grid corners so micron-quantized vertices stay distinct
    let t_eps = (0.004 / step.min(dx).min(dy).min(dz)).clamp(1e-3, 0.04);

    let mut edge_vert_map: HashMap<(usize, usize), u32> = HashMap::new();
    let mut welded_pos: Vec<Vec3> = Vec::new();
    let mut tris: Vec<[u32; 3]> = Vec::new();

    let push_oriented_tri = |welded: &[Vec3],
                             tris_out: &mut Vec<[u32; 3]>,
                             v0: u32,
                             v1: u32,
                             v2: u32,
                             outward_hint: Vec3| {
        if v0 == v1 || v1 == v2 || v2 == v0 {
            return;
        }
        let p0 = welded[v0 as usize];
        let p1 = welded[v1 as usize];
        let p2 = welded[v2 as usize];
        let n = p1.sub(p0).cross(p2.sub(p0));
        if n.dot(outward_hint) >= 0.0 {
            tris_out.push([v0, v1, v2]);
        } else {
            tris_out.push([v0, v2, v1]);
        }
    };

    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let c = [
                    node_idx(ix, iy, iz),
                    node_idx(ix + 1, iy, iz),
                    node_idx(ix, iy + 1, iz),
                    node_idx(ix + 1, iy + 1, iz),
                    node_idx(ix, iy, iz + 1),
                    node_idx(ix + 1, iy, iz + 1),
                    node_idx(ix, iy + 1, iz + 1),
                    node_idx(ix + 1, iy + 1, iz + 1),
                ];

                // Quick cube skip: all 8 corners same sign -> no zero crossing inside cube
                let first_neg = values[c[0]] < 0.0;
                if c[1..].iter().all(|&id| (values[id] < 0.0) == first_neg) {
                    continue;
                }

                for tet in KUHN_TETS {
                    let mut inside = [0usize; 4];
                    let mut outside = [0usize; 4];
                    let mut n_in = 0usize;
                    let mut n_out = 0usize;
                    for &corner in &tet {
                        let nid = c[corner];
                        if values[nid] < 0.0 {
                            inside[n_in] = nid;
                            n_in += 1;
                        } else {
                            outside[n_out] = nid;
                            n_out += 1;
                        }
                    }

                    if n_in == 0 || n_in == 4 {
                        continue;
                    }

                    // Exact outward direction from solid centroid to air centroid inside this simplex
                    let mut in_c = Vec3::ZERO;
                    for &id in &inside[..n_in] {
                        in_c = in_c.add(positions[id]);
                    }
                    in_c = in_c.scale(1.0 / n_in as f32);

                    let mut out_c = Vec3::ZERO;
                    for &id in &outside[..n_out] {
                        out_c = out_c.add(positions[id]);
                    }
                    out_c = out_c.scale(1.0 / n_out as f32);
                    let outward = out_c.sub(in_c);

                    match n_in {
                        1 => {
                            let i0 = inside[0];
                            let v0 = edge_vert(
                                i0,
                                outside[0],
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            let v1 = edge_vert(
                                i0,
                                outside[1],
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            let v2 = edge_vert(
                                i0,
                                outside[2],
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            push_oriented_tri(&welded_pos, &mut tris, v0, v1, v2, outward);
                        }
                        3 => {
                            let o0 = outside[0];
                            let v0 = edge_vert(
                                inside[0],
                                o0,
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            let v1 = edge_vert(
                                inside[1],
                                o0,
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            let v2 = edge_vert(
                                inside[2],
                                o0,
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            push_oriented_tri(&welded_pos, &mut tris, v0, v1, v2, outward);
                        }
                        2 => {
                            let e00 = edge_vert(
                                inside[0],
                                outside[0],
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            let e01 = edge_vert(
                                inside[0],
                                outside[1],
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            let e11 = edge_vert(
                                inside[1],
                                outside[1],
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            let e10 = edge_vert(
                                inside[1],
                                outside[0],
                                &positions,
                                &values,
                                t_eps,
                                &mut edge_vert_map,
                                &mut welded_pos,
                            );
                            push_oriented_tri(&welded_pos, &mut tris, e00, e01, e11, outward);
                            push_oriented_tri(&welded_pos, &mut tris, e00, e11, e10, outward);
                        }
                        _ => {}
                    }
                }
            }
        }
    }

    // Build welded indexed SceneMesh with area-weighted smooth vertex normals & manifold check
    let (scene, volume_mm3, boundary_edges, is_manifold) =
        build_indexed_tpms_scene(name, &welded_pos, &tris);

    // Compute exact solid fraction & mass savings
    let domain_vol = if let Some(bvh) = enclosing_solid
        && !bvh.is_empty()
    {
        let box_v = (sz.x * sz.y * sz.z).max(1e-3);
        let grid_interior = ((nx - 1) * (ny - 1) * (nz - 1)).max(1) as f32;
        box_v * (domain_samples as f32 / grid_interior).clamp(0.05, 1.0)
    } else {
        (sz.x * sz.y * sz.z).max(1e-3)
    };

    let solid_fraction = if volume_mm3 > 1e-4 {
        (volume_mm3 / domain_vol).clamp(0.0, 1.0)
    } else if domain_samples > 0 {
        (solid_samples as f32 / domain_samples as f32).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mass_saving_pct = ((1.0 - solid_fraction) * 100.0).clamp(0.0, 100.0);

    // Physical minimum sheet wall thickness: 2 * t_min / (k * grad_factor)
    let t_min = sheet_threshold_for_density(spec.kind, spec.min_density);
    let k = TAU / spec.cell_size_mm.max(0.5);
    let tpms_min_wall = (2.0 * t_min) / (k * grad_factor_for_kind(spec.kind));
    let min_strut_mm = if spec.skin_thickness_mm > 1e-4 {
        tpms_min_wall.min(spec.skin_thickness_mm)
    } else {
        tpms_min_wall
    };

    let report = TpmsLatticeReport {
        kind: spec.kind,
        solid_fraction,
        min_strut_mm,
        triangle_count: tris.len(),
        mass_saving_pct,
        watertight_boundary_edges: boundary_edges,
        is_manifold,
    };

    (scene, report)
}

#[inline]
fn edge_vert(
    u: usize,
    v: usize,
    positions: &[Vec3],
    values: &[f32],
    t_eps: f32,
    edge_vert_map: &mut HashMap<(usize, usize), u32>,
    welded_pos: &mut Vec<Vec3>,
) -> u32 {
    let key = if u < v { (u, v) } else { (v, u) };
    if let Some(&vid) = edge_vert_map.get(&key) {
        return vid;
    }
    let (a, b) = key;
    let va = values[a];
    let vb = values[b];
    let t = (-va / (vb - va)).clamp(t_eps, 1.0 - t_eps);
    let pa = positions[a];
    let pb = positions[b];
    let pos = pa.add(pb.sub(pa).scale(t));
    let vid = welded_pos.len() as u32;
    welded_pos.push(pos);
    edge_vert_map.insert(key, vid);
    vid
}

fn build_indexed_tpms_scene(
    name: &str,
    positions: &[Vec3],
    tris: &[[u32; 3]],
) -> (SceneMesh, f32, usize, bool) {
    let mut normals_acc = vec![Vec3::ZERO; positions.len()];
    let mut directed: HashMap<(u32, u32), u32> = HashMap::with_capacity(tris.len() * 3);
    let mut edge_normals: HashMap<(u32, u32), (Vec3, Option<Vec3>)> =
        HashMap::with_capacity(tris.len() * 2);

    let mut signed_vol_6 = 0.0f64;
    let mut area_sum = 0.0f64;
    let mut centroid_sum = [0.0f64; 3];
    let mut normal_sum = [0.0f64; 3];
    let mut max_overhang = 0.0f32;
    let mut bounds = Aabb::EMPTY;

    let mut indices = Vec::with_capacity(tris.len() * 3);

    for &[i0, i1, i2] in tris {
        let p0 = positions[i0 as usize];
        let p1 = positions[i1 as usize];
        let p2 = positions[i2 as usize];
        let cross = p1.sub(p0).cross(p2.sub(p0));
        let len = cross.len();

        normals_acc[i0 as usize] = normals_acc[i0 as usize].add(cross);
        normals_acc[i1 as usize] = normals_acc[i1 as usize].add(cross);
        normals_acc[i2 as usize] = normals_acc[i2 as usize].add(cross);

        bounds.include_point(p0);
        bounds.include_point(p1);
        bounds.include_point(p2);

        let p0x = p0.x as f64;
        let p0y = p0.y as f64;
        let p0z = p0.z as f64;
        let p1x = p1.x as f64;
        let p1y = p1.y as f64;
        let p1z = p1.z as f64;
        let p2x = p2.x as f64;
        let p2y = p2.y as f64;
        let p2z = p2.z as f64;
        let cx = p1y * p2z - p1z * p2y;
        let cy = p1z * p2x - p1x * p2z;
        let cz = p1x * p2y - p1y * p2x;
        signed_vol_6 += p0x * cx + p0y * cy + p0z * cz;

        if len > 1e-9 {
            let area = 0.5 * len as f64;
            let gn = cross.scale(1.0 / len);
            let center = p0.add(p1).add(p2).scale(1.0 / 3.0);
            area_sum += area;
            centroid_sum[0] += center.x as f64 * area;
            centroid_sum[1] += center.y as f64 * area;
            centroid_sum[2] += center.z as f64 * area;
            normal_sum[0] += gn.x as f64 * area;
            normal_sum[1] += gn.y as f64 * area;
            normal_sum[2] += gn.z as f64 * area;
            if gn.z < -0.01 && center.z > 0.25 {
                let ov = (-gn.z).clamp(0.0, 1.0).asin().to_degrees();
                if ov > max_overhang {
                    max_overhang = ov;
                }
            }

            for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
                *directed.entry((a, b)).or_insert(0) += 1;
                let uk = if a < b { (a, b) } else { (b, a) };
                edge_normals
                    .entry(uk)
                    .and_modify(|e| {
                        if e.1.is_none() {
                            e.1 = Some(gn);
                        }
                    })
                    .or_insert((gn, None));
            }
        } else {
            for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
                *directed.entry((a, b)).or_insert(0) += 1;
            }
        }

        indices.push(i0);
        indices.push(i1);
        indices.push(i2);
    }

    let mut boundary_edges = 0usize;
    let mut duplicate_edges = 0usize;
    for (&(u, v), &cnt) in &directed {
        if cnt != 1 {
            duplicate_edges += 1;
        }
        if directed.get(&(v, u)).copied().unwrap_or(0) != 1 {
            boundary_edges += 1;
        }
    }

    let volume_mm3 = (signed_vol_6 / 6.0) as f32;
    let is_manifold =
        !tris.is_empty() && boundary_edges == 0 && duplicate_edges == 0 && volume_mm3 > 1e-3;

    let color = [0.76, 0.79, 0.84];
    let face_id = 1u32;
    let part_id = 0u32;

    let vertices: Vec<Vertex> = positions
        .iter()
        .zip(normals_acc.iter())
        .map(|(&p, &na)| {
            let n = na.normalize();
            let ov = if n.z < -0.01 && p.z > 0.25 {
                (-n.z).clamp(0.0, 1.0).asin().to_degrees()
            } else {
                0.0
            };
            Vertex {
                pos: p.to_array(),
                normal: n.to_array(),
                color,
                face_id,
                part_id,
                overhang_deg: ov,
                diff_tag: 0.0,
            }
        })
        .collect();

    // Extract sharp feature edges where clipped against bounding planes (> 32 deg crease)
    let cos_sharp = 32.0f32.to_radians().cos();
    let mut edges = Vec::new();
    for (&(a, b), &(n0, n1_opt)) in &edge_normals {
        let is_sharp = match n1_opt {
            None => true,
            Some(n1) => n0.dot(n1) < cos_sharp,
        };
        if is_sharp {
            edges.push(EdgeSegment {
                a: positions[a as usize].to_array(),
                b: positions[b as usize].to_array(),
                part_id,
                face_id,
            });
        }
    }

    let centroid = if area_sum > 1e-9 {
        Vec3::new(
            (centroid_sum[0] / area_sum) as f32,
            (centroid_sum[1] / area_sum) as f32,
            (centroid_sum[2] / area_sum) as f32,
        )
    } else {
        bounds.center()
    };
    let avg_normal = Vec3::new(
        normal_sum[0] as f32,
        normal_sum[1] as f32,
        normal_sum[2] as f32,
    )
    .normalize();

    let density_g_cm3 = 1.27f32;
    let mass_g = (volume_mm3.abs() / 1000.0) * density_g_cm3;

    let scene = SceneMesh {
        name: name.to_string(),
        parts: vec![PartInstance {
            part_id,
            name: name.to_string(),
            label: format!("{name} TPMS Lattice"),
            material: "PETG-CF".into(),
            kind: PartKind::Printed,
            color,
            explode_dir: Vec3::ZERO,
            mass_g,
            volume_mm3: volume_mm3.abs(),
            bounds,
            watertight: is_manifold,
            visible: true,
        }],
        faces: vec![FaceMeta {
            face_id,
            path: format!("{name}.tpms"),
            part_id,
            part_name: name.to_string(),
            kind: SurfaceKind::Freeform,
            area_mm2: area_sum as f32,
            centroid,
            normal: avg_normal,
            overhang_deg: max_overhang,
            min_wall_mm: None,
            color,
            is_bought: false,
            diff: DiffTag::Unchanged,
        }],
        vertices,
        indices,
        edges,
        bounds,
        total_mass_g: mass_g,
        watertight: is_manifold,
    };

    (scene, volume_mm3.abs(), boundary_edges, is_manifold)
}
