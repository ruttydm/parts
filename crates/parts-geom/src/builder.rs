use crate::{
    Aabb, DiffTag, EdgeSegment, FaceMeta, PartInstance, PartKind, SceneMesh, SurfaceKind, Vec3,
    Vertex,
};
use std::collections::HashMap;

const QUANT_SCALE: f64 = 1000.0; // 1 micron quantization grid for topology checks
const SHARP_EDGE_DEG: f32 = 26.0;

pub(crate) type PosKey = (i64, i64, i64);
pub(crate) type EdgeKey = (PosKey, PosKey);

#[inline]
pub(crate) fn quantize(p: Vec3) -> PosKey {
    (
        (p.x as f64 * QUANT_SCALE).round() as i64,
        (p.y as f64 * QUANT_SCALE).round() as i64,
        (p.z as f64 * QUANT_SCALE).round() as i64,
    )
}

#[inline]
pub(crate) fn tri_overhang_deg(normal: Vec3, center: Vec3) -> f32 {
    if normal.z < -0.01 && center.z > 0.25 {
        (-normal.z).clamp(0.0, 1.0).asin().to_degrees()
    } else {
        0.0
    }
}

struct FaceAccum {
    face_id: u32,
    path: String,
    kind: SurfaceKind,
    color: [f32; 3],
    min_wall_mm: Option<f32>,
    diff: DiffTag,
    area_mm2: f64,
    centroid_sum: [f64; 3],
    normal_sum: [f64; 3],
    max_overhang_deg: f32,
}

#[derive(Clone, Copy)]
struct EdgeIncident {
    face_id: u32,
    normal: Vec3,
    a: Vec3,
    b: Vec3,
}

pub(crate) struct SceneBuilder {
    name: String,
    parts: Vec<PartInstance>,
    faces: Vec<FaceMeta>,
    vertices: Vec<Vertex>,
    indices: Vec<u32>,
    edges: Vec<EdgeSegment>,
    bounds: Aabb,
    total_mass_g: f32,
    all_watertight: bool,
    next_face_id: u32,
    next_part_id: u32,
}

impl SceneBuilder {
    pub(crate) fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            parts: Vec::new(),
            faces: Vec::new(),
            vertices: Vec::new(),
            indices: Vec::new(),
            edges: Vec::new(),
            bounds: Aabb::EMPTY,
            total_mass_g: 0.0,
            all_watertight: true,
            next_face_id: 1,
            next_part_id: 0,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn start_part(
        &mut self,
        name: impl Into<String>,
        label: impl Into<String>,
        material: impl Into<String>,
        kind: PartKind,
        color: [f32; 3],
        explode_dir: Vec3,
        density_g_cm3: f32,
    ) -> PartBuilder {
        let part_id = self.next_part_id;
        self.next_part_id += 1;
        let is_bought = matches!(kind, PartKind::Bought { .. });
        PartBuilder {
            part_id,
            name: name.into(),
            label: label.into(),
            material: material.into(),
            kind,
            color,
            explode_dir,
            density_g_cm3,
            is_bought,
            faces: Vec::new(),
            face_lookup: HashMap::new(),
            vertices: Vec::new(),
            indices: Vec::new(),
            bounds: Aabb::EMPTY,
            signed_vol_6: 0.0,
            next_face_id: self.next_face_id,
        }
    }

    pub(crate) fn finish(self) -> SceneMesh {
        let watertight = !self.parts.is_empty() && self.all_watertight;
        SceneMesh {
            name: self.name,
            parts: self.parts,
            faces: self.faces,
            vertices: self.vertices,
            indices: self.indices,
            edges: self.edges,
            bounds: self.bounds,
            total_mass_g: self.total_mass_g,
            watertight,
        }
    }
}

pub(crate) struct PartBuilder {
    part_id: u32,
    name: String,
    label: String,
    material: String,
    kind: PartKind,
    color: [f32; 3],
    explode_dir: Vec3,
    density_g_cm3: f32,
    is_bought: bool,
    faces: Vec<FaceAccum>,
    face_lookup: HashMap<u32, usize>,
    vertices: Vec<Vertex>,
    indices: Vec<u32>,
    bounds: Aabb,
    signed_vol_6: f64,
    next_face_id: u32,
}

impl PartBuilder {
    pub(crate) fn add_face(
        &mut self,
        path: impl Into<String>,
        kind: SurfaceKind,
        color: [f32; 3],
        min_wall_mm: Option<f32>,
        diff: DiffTag,
    ) -> u32 {
        let face_id = self.next_face_id;
        self.next_face_id += 1;
        let idx = self.faces.len();
        self.faces.push(FaceAccum {
            face_id,
            path: path.into(),
            kind,
            color,
            min_wall_mm,
            diff,
            area_mm2: 0.0,
            centroid_sum: [0.0; 3],
            normal_sum: [0.0; 3],
            max_overhang_deg: 0.0,
        });
        self.face_lookup.insert(face_id, idx);
        face_id
    }

    /// Push a single CCW outward-wound triangle with explicit per-vertex normals.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn push_tri(
        &mut self,
        face_id: u32,
        p0: Vec3,
        p1: Vec3,
        p2: Vec3,
        n0: Vec3,
        n1: Vec3,
        n2: Vec3,
    ) {
        let e1 = p1.sub(p0);
        let e2 = p2.sub(p0);
        let cross = e1.cross(e2);
        let area2 = cross.len();
        if area2 < 1e-8 {
            return;
        }
        let area = 0.5 * area2 as f64;
        let geo_n = cross.scale(1.0 / area2);
        let center = p0.add(p1).add(p2).scale(1.0 / 3.0);
        let overhang = if self.is_bought {
            0.0
        } else {
            tri_overhang_deg(geo_n, center)
        };

        // Signed volume contribution: dot(p0, cross(p1, p2)) / 6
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
        self.signed_vol_6 += p0x * cx + p0y * cy + p0z * cz;

        self.bounds.include_point(p0);
        self.bounds.include_point(p1);
        self.bounds.include_point(p2);

        let fidx = self.face_lookup[&face_id];
        let f = &mut self.faces[fidx];
        f.area_mm2 += area;
        f.centroid_sum[0] += center.x as f64 * area;
        f.centroid_sum[1] += center.y as f64 * area;
        f.centroid_sum[2] += center.z as f64 * area;
        f.normal_sum[0] += geo_n.x as f64 * area;
        f.normal_sum[1] += geo_n.y as f64 * area;
        f.normal_sum[2] += geo_n.z as f64 * area;
        if overhang > f.max_overhang_deg {
            f.max_overhang_deg = overhang;
        }

        let color = f.color;
        let diff_tag = f.diff.as_f32();
        let base = self.vertices.len() as u32;
        let pts = [
            (p0, n0.normalize()),
            (p1, n1.normalize()),
            (p2, n2.normalize()),
        ];
        for (p, n) in pts {
            self.vertices.push(Vertex {
                pos: p.to_array(),
                normal: n.to_array(),
                color,
                face_id,
                part_id: self.part_id,
                overhang_deg: overhang,
                diff_tag,
            });
        }
        self.indices.push(base);
        self.indices.push(base + 1);
        self.indices.push(base + 2);
    }

    /// Push a flat planar CCW triangle (analytical face normal).
    pub(crate) fn push_tri_flat(&mut self, face_id: u32, p0: Vec3, p1: Vec3, p2: Vec3) {
        let n = p1.sub(p0).cross(p2.sub(p0)).normalize();
        self.push_tri(face_id, p0, p1, p2, n, n, n);
    }

    /// Push a flat planar CCW quad `(p0, p1, p2, p3)` split into `(p0, p1, p2)` + `(p0, p2, p3)`.
    pub(crate) fn push_quad_flat(&mut self, face_id: u32, p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3) {
        self.push_tri_flat(face_id, p0, p1, p2);
        self.push_tri_flat(face_id, p0, p2, p3);
    }

    /// Push a smooth CCW quad with explicit per-vertex normals.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn push_quad_smooth(
        &mut self,
        face_id: u32,
        p0: Vec3,
        p1: Vec3,
        p2: Vec3,
        p3: Vec3,
        n0: Vec3,
        n1: Vec3,
        n2: Vec3,
        n3: Vec3,
    ) {
        self.push_tri(face_id, p0, p1, p2, n0, n1, n2);
        self.push_tri(face_id, p0, p2, p3, n0, n2, n3);
    }

    /// Push a closed annular revolved solid around an axis (axis_origin + t * axis_dir).
    /// `profile` is a closed CCW loop of `(axial, radial)` points (where `axial` is along `axis_dir`
    /// and `radial >= 0` is distance from axis).
    /// Each edge `i -> (i+1) % len` uses `face_ids[i]` and `smooth_flags[i]`.
    pub(crate) fn push_revolved_loop(
        &mut self,
        origin: Vec3,
        axis_dir: Vec3,
        profile: &[(f32, f32)],
        edge_faces: &[u32],
        edge_smooth: &[bool],
        segments: usize,
    ) {
        let axis = axis_dir.normalize();
        let ref_v = if axis.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
        let u_vec = axis.cross(ref_v).normalize();
        let v_vec = axis.cross(u_vec).normalize();

        let n_prof = profile.len();
        assert_eq!(n_prof, edge_faces.len());
        assert_eq!(n_prof, edge_smooth.len());

        // Precompute circle trig so shared vertices are bit-identical
        let mut cos_t = Vec::with_capacity(segments);
        let mut sin_t = Vec::with_capacity(segments);
        for s in 0..segments {
            let theta = (s as f32 / segments as f32) * std::f32::consts::TAU;
            cos_t.push(theta.cos());
            sin_t.push(theta.sin());
        }

        let pt = |axial: f32, radial: f32, s: usize| -> Vec3 {
            let rad_dir = u_vec.scale(cos_t[s]).add(v_vec.scale(sin_t[s]));
            origin.add(axis.scale(axial)).add(rad_dir.scale(radial))
        };
        let rad_dir = |s: usize| -> Vec3 { u_vec.scale(cos_t[s]).add(v_vec.scale(sin_t[s])) };

        // Check orientation of 2D profile (axial, radial): positive signed area in (axial, radial)
        // means outward normal is (dr, -da) in (axial, radial).
        let mut area2 = 0.0f32;
        for i in 0..n_prof {
            let (a0, r0) = profile[i];
            let (a1, r1) = profile[(i + 1) % n_prof];
            area2 += a0 * r1 - a1 * r0;
        }
        let sign = if area2 >= 0.0 { 1.0f32 } else { -1.0f32 };

        for i in 0..n_prof {
            let (a0, r0) = profile[i];
            let (a1, r1) = profile[(i + 1) % n_prof];
            let fid = edge_faces[i];
            let smooth = edge_smooth[i];

            let da = a1 - a0;
            let dr = r1 - r0;
            // Outward 2D normal in (axial, radial): for CCW profile (area2 > 0), right-hand normal is (dr, -da)
            let na = sign * dr;
            let nr = -sign * da;

            for s in 0..segments {
                let sn = (s + 1) % segments;
                if r0 < 1e-5 && r1 < 1e-5 {
                    continue;
                }
                let p00 = pt(a0, r0, s);
                let p10 = pt(a1, r1, s);
                let p11 = pt(a1, r1, sn);
                let p01 = pt(a0, r0, sn);

                // Compute desired outward normal at midpoint to choose CCW order consistently
                let n_s = axis.scale(na).add(rad_dir(s).scale(nr)).normalize();
                let n_sn = axis.scale(na).add(rad_dir(sn).scale(nr)).normalize();

                if r0 < 1e-5 {
                    // Triangle fan from pole p00
                    let tri_n = p10.sub(p00).cross(p11.sub(p00));
                    if tri_n.dot(n_s) >= 0.0 {
                        if smooth {
                            self.push_tri(fid, p00, p10, p11, n_s, n_s, n_sn);
                        } else {
                            self.push_tri_flat(fid, p00, p10, p11);
                        }
                    } else if smooth {
                        self.push_tri(fid, p00, p11, p10, n_s, n_sn, n_s);
                    } else {
                        self.push_tri_flat(fid, p00, p11, p10);
                    }
                } else if r1 < 1e-5 {
                    // Triangle fan to pole p10
                    let tri_n = p00.sub(p10).cross(p01.sub(p10));
                    if tri_n.dot(n_s) >= 0.0 {
                        if smooth {
                            self.push_tri(fid, p10, p00, p01, n_s, n_s, n_sn);
                        } else {
                            self.push_tri_flat(fid, p10, p00, p01);
                        }
                    } else if smooth {
                        self.push_tri(fid, p10, p01, p00, n_s, n_sn, n_s);
                    } else {
                        self.push_tri_flat(fid, p10, p01, p00);
                    }
                } else {
                    let test_n = p10.sub(p00).cross(p11.sub(p00));
                    if test_n.dot(n_s) >= 0.0 {
                        if smooth {
                            self.push_quad_smooth(fid, p00, p10, p11, p01, n_s, n_s, n_sn, n_sn);
                        } else {
                            self.push_quad_flat(fid, p00, p10, p11, p01);
                        }
                    } else if smooth {
                        self.push_quad_smooth(fid, p00, p01, p11, p10, n_s, n_sn, n_sn, n_s);
                    } else {
                        self.push_quad_flat(fid, p00, p01, p11, p10);
                    }
                }
            }
        }
    }

    pub(crate) fn finish(self, scene: &mut SceneBuilder) {
        let mut directed: HashMap<EdgeKey, u32> = HashMap::with_capacity(self.indices.len());
        let mut undirected: HashMap<EdgeKey, Vec<EdgeIncident>> =
            HashMap::with_capacity(self.indices.len() / 2);

        for tri in self.indices.as_chunks::<3>().0 {
            let v0 = self.vertices[tri[0] as usize];
            let v1 = self.vertices[tri[1] as usize];
            let v2 = self.vertices[tri[2] as usize];
            let p0 = Vec3::from_array(v0.pos);
            let p1 = Vec3::from_array(v1.pos);
            let p2 = Vec3::from_array(v2.pos);
            let k0 = quantize(p0);
            let k1 = quantize(p1);
            let k2 = quantize(p2);
            if k0 == k1 || k1 == k2 || k2 == k0 {
                continue;
            }
            let tri_n = p1.sub(p0).cross(p2.sub(p0)).normalize();
            let fid = v0.face_id;

            let tri_edges = [(k0, k1, p0, p1), (k1, k2, p1, p2), (k2, k0, p2, p0)];
            for (ka, kb, pa, pb) in tri_edges {
                *directed.entry((ka, kb)).or_insert(0) += 1;
                let (uk0, uk1) = if ka < kb { (ka, kb) } else { (kb, ka) };
                undirected
                    .entry((uk0, uk1))
                    .or_default()
                    .push(EdgeIncident {
                        face_id: fid,
                        normal: tri_n,
                        a: pa,
                        b: pb,
                    });
            }
        }

        let volume_mm3 = (self.signed_vol_6 / 6.0) as f32;
        let manifold_closed = !directed.is_empty()
            && volume_mm3 > 1e-3
            && directed
                .iter()
                .all(|(&(u, v), &cnt)| cnt == 1 && directed.get(&(v, u)).copied() == Some(1));

        let face_base: HashMap<u32, &str> = self
            .faces
            .iter()
            .map(|f| {
                let base = f.path.split('[').next().unwrap_or(f.path.as_str());
                (f.face_id, base)
            })
            .collect();

        let cos_sharp = SHARP_EDGE_DEG.to_radians().cos();
        let cos_coplanar = 0.996_f32;
        let mut part_edges = Vec::new();
        for incidents in undirected.values() {
            if incidents.is_empty() {
                continue;
            }
            let emit = if incidents.len() == 1 {
                true
            } else {
                let mut sharp = false;
                'outer: for i in 0..incidents.len() {
                    for j in (i + 1)..incidents.len() {
                        let dot_n = incidents[i].normal.dot(incidents[j].normal);
                        if dot_n < cos_sharp {
                            sharp = true;
                            break 'outer;
                        }
                        if incidents[i].face_id != incidents[j].face_id {
                            let bi = face_base.get(&incidents[i].face_id).copied().unwrap_or("");
                            let bj = face_base.get(&incidents[j].face_id).copied().unwrap_or("");
                            if bi != bj || dot_n < cos_coplanar {
                                sharp = true;
                                break 'outer;
                            }
                        }
                    }
                }
                sharp
            };
            if emit {
                let first = incidents[0];
                part_edges.push(EdgeSegment {
                    a: first.a.to_array(),
                    b: first.b.to_array(),
                    part_id: self.part_id,
                    face_id: first.face_id,
                });
            }
        }

        let v_offset = scene.vertices.len() as u32;
        scene.vertices.extend(self.vertices);
        scene
            .indices
            .extend(self.indices.into_iter().map(|i| i + v_offset));
        scene.edges.extend(part_edges);

        for f in self.faces {
            let area = f.area_mm2.max(0.0);
            let centroid = if area > 1e-9 {
                Vec3::new(
                    (f.centroid_sum[0] / area) as f32,
                    (f.centroid_sum[1] / area) as f32,
                    (f.centroid_sum[2] / area) as f32,
                )
            } else {
                Vec3::ZERO
            };
            let n_vec = Vec3::new(
                f.normal_sum[0] as f32,
                f.normal_sum[1] as f32,
                f.normal_sum[2] as f32,
            );
            let normal = if n_vec.len() > 1e-4 {
                n_vec.normalize()
            } else {
                match f.kind {
                    SurfaceKind::Cylinder { axis, .. } => axis.normalize(),
                    _ => Vec3::Z,
                }
            };
            scene.faces.push(FaceMeta {
                face_id: f.face_id,
                path: f.path,
                part_id: self.part_id,
                part_name: self.name.clone(),
                kind: f.kind,
                area_mm2: area as f32,
                centroid,
                normal,
                overhang_deg: f.max_overhang_deg,
                min_wall_mm: f.min_wall_mm,
                color: f.color,
                is_bought: self.is_bought,
                diff: f.diff,
            });
        }

        let mass_g = (volume_mm3.abs() / 1000.0) * self.density_g_cm3;
        scene.total_mass_g += mass_g;
        scene.bounds.include_aabb(self.bounds);
        scene.all_watertight &= manifold_closed;
        scene.next_face_id = self.next_face_id;

        scene.parts.push(PartInstance {
            part_id: self.part_id,
            name: self.name,
            label: self.label,
            material: self.material,
            kind: self.kind,
            color: self.color,
            explode_dir: self.explode_dir,
            mass_g,
            volume_mm3: volume_mm3.abs(),
            bounds: self.bounds,
            watertight: manifold_closed,
            visible: true,
        });
    }
}
