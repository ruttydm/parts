//! Recognize mechanical features and assign semantic paths to unnamed faces.

use super::is_unnamed_or_generic_face;
use crate::brep::ortho_basis;
use crate::builder::{PosKey, quantize};
use crate::{SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::TAU;

/// Semantic mechanical feature class recognized automatically on imported STEP geometry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FeatureKind {
    ThroughBore,
    BlindBore,
    Counterbore,
    BossOrShaft,
    DatumPlane,
    Pocket,
}

/// A single recognized mechanical feature on an imported STEP part.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RecognizedFeature {
    pub kind: FeatureKind,
    pub path: String,
    pub part_id: u32,
    pub part_name: String,
    pub face_ids: Vec<u32>,
    pub centroid: Vec3,
    pub axis: Vec3,
    pub diameter_mm: Option<f32>,
    pub counterbore_diameter_mm: Option<f32>,
    pub depth_mm: Option<f32>,
    pub area_mm2: f32,
    pub metric_thread_hint: Option<String>,
}

/// Summary report emitted by automatic STEP mechanical feature recognition.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct StepFeatureReport {
    pub features: Vec<RecognizedFeature>,
    pub bores: usize,
    pub counterbores: usize,
    pub bosses: usize,
    pub datums: usize,
    pub pockets: usize,
    pub renamed_faces: usize,
    pub preserved_faces: usize,
}

impl StepFeatureReport {
    /// Return all recognized features matching `kind`.
    pub fn by_kind(&self, kind: FeatureKind) -> Vec<&RecognizedFeature> {
        self.features.iter().filter(|f| f.kind == kind).collect()
    }
}

fn canonical_axis_f32(ax: Vec3) -> Vec3 {
    let a = ax.normalize();
    if a.z < -1e-4 || (a.z.abs() <= 1e-4 && (a.y < -1e-4 || (a.y.abs() <= 1e-4 && a.x < 0.0))) {
        a.scale(-1.0)
    } else {
        a
    }
}

#[derive(Debug, Clone)]
struct CylFaceGeom {
    face_idx: usize,
    face_id: u32,
    part_id: u32,
    radius: f32,
    axis: Vec3,
    axis_center: Vec3,
    s_min: f32,
    s_max: f32,
    is_inward: bool,
    angular_span_rad: f32,
    area_mm2: f32,
}

#[derive(Debug, Clone)]
struct CylCluster {
    part_id: u32,
    face_indices: Vec<usize>,
    face_ids: Vec<u32>,
    radius: f32,
    axis: Vec3,
    axis_center: Vec3,
    s_min: f32,
    s_max: f32,
    is_inward: bool,
    total_angle_rad: f32,
    area_mm2: f32,
}

impl CylCluster {
    fn mid_point(&self) -> Vec3 {
        let s_mid = 0.5 * (self.s_min + self.s_max);
        let cur_s = self.axis_center.dot(self.axis);
        self.axis_center.add(self.axis.scale(s_mid - cur_s))
    }

    fn length(&self) -> f32 {
        (self.s_max - self.s_min).max(0.0)
    }
}

/// Inspect a `SceneMesh` and classify its mechanical features (through bores, blind bores,
/// counterbores, bosses/shafts, planar datums, and recessed pockets) without mutating `mesh`.
pub fn inspect_step_features(mesh: &SceneMesh) -> StepFeatureReport {
    run_feature_recognition(mesh, None)
}

/// Automatically recognize mechanical features on `mesh` and assign crisp deterministic semantic
/// paths to all unnamed/generic faces while preserving meaningful existing semantic face names
/// verbatim!
pub fn recognize_step_features(mesh: &mut SceneMesh) -> StepFeatureReport {
    let mut renames: HashMap<usize, String> = HashMap::new();
    let mut report = run_feature_recognition(mesh, Some(&mut renames));

    let mut renamed = 0usize;
    let mut preserved = 0usize;
    for (idx, face) in mesh.faces.iter_mut().enumerate() {
        if !is_unnamed_or_generic_face(Some(&face.path)) {
            preserved += 1;
        } else if let Some(new_path) = renames.get(&idx) {
            face.path = new_path.clone();
            renamed += 1;
        }
    }
    report.renamed_faces = renamed;
    report.preserved_faces = preserved;
    report
}

fn run_feature_recognition(
    mesh: &SceneMesh,
    mut renames_out: Option<&mut HashMap<usize, String>>,
) -> StepFeatureReport {
    let mut report = StepFeatureReport::default();
    if mesh.parts.is_empty() || mesh.faces.is_empty() {
        return report;
    }

    // Index triangles per face_id
    let mut face_tris: HashMap<u32, Vec<[Vec3; 3]>> = HashMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        face_tris.entry(v0.face_id).or_default().push([
            Vec3::from_array(v0.pos),
            Vec3::from_array(v1.pos),
            Vec3::from_array(v2.pos),
        ]);
    }

    // Build edge -> adjacent face_ids per part for recessed pocket wall adjacency
    let mut part_edge_faces: HashMap<u32, HashMap<(PosKey, PosKey), Vec<u32>>> = HashMap::new();
    let mut face_z_range: HashMap<u32, (f32, f32)> = HashMap::new();
    for (&fid, tris) in &face_tris {
        let mut zmin = f32::INFINITY;
        let mut zmax = f32::NEG_INFINITY;
        for &[p0, p1, p2] in tris {
            for p in [p0, p1, p2] {
                zmin = zmin.min(p.z);
                zmax = zmax.max(p.z);
            }
        }
        face_z_range.insert(fid, (zmin, zmax));
    }
    for f in &mesh.faces {
        if let Some(tris) = face_tris.get(&f.face_id) {
            let emap = part_edge_faces.entry(f.part_id).or_default();
            for &[p0, p1, p2] in tris {
                let k0 = quantize(p0);
                let k1 = quantize(p1);
                let k2 = quantize(p2);
                for (a, b) in [(k0, k1), (k1, k2), (k2, k0)] {
                    let ek = if a < b { (a, b) } else { (b, a) };
                    let list = emap.entry(ek).or_default();
                    if !list.contains(&f.face_id) {
                        list.push(f.face_id);
                    }
                }
            }
        }
    }

    // Process each part independently
    for part in &mesh.parts {
        let part_face_indices: Vec<usize> = mesh
            .faces
            .iter()
            .enumerate()
            .filter(|(_, f)| f.part_id == part.part_id)
            .map(|(i, _)| i)
            .collect();
        if part_face_indices.is_empty() {
            continue;
        }

        // 1. Analyze every cylindrical face on this part
        let mut cyl_geoms: Vec<CylFaceGeom> = Vec::new();
        for &fidx in &part_face_indices {
            let f = &mesh.faces[fidx];
            if let SurfaceKind::Cylinder { radius, axis } = f.kind
                && let Some(tris) = face_tris.get(&f.face_id)
                && let Some(cg) = analyze_cylindrical_face(
                    fidx,
                    f.face_id,
                    part.part_id,
                    radius,
                    axis,
                    f.area_mm2,
                    tris,
                )
            {
                cyl_geoms.push(cg);
            }
        }

        // 2. Merge coaxial split cylinder halves (same part, same inwardness, same radius, overlapping axial span)
        let clusters = cluster_split_cylinders(cyl_geoms);

        // Separate inward bore clusters vs outward boss/shaft clusters (filter out small < 220° corner fillets!)
        let mut inward_clusters: Vec<CylCluster> = Vec::new();
        let mut outward_clusters: Vec<CylCluster> = Vec::new();
        for cl in clusters {
            if cl.total_angle_rad < 3.8 {
                // Reject 90°/180° corner fillets & half-round slots
                continue;
            }
            if cl.is_inward {
                inward_clusters.push(cl);
            } else {
                outward_clusters.push(cl);
            }
        }

        struct PendingPartFeature {
            base_key: String,
            always_index: bool,
            feature: RecognizedFeature,
            sub_renames: Vec<(usize, String)>,
        }

        // 3. Detect Counterbores (coaxial inward cylinder pairs meeting at an annular step)
        let mut used_inward = vec![false; inward_clusters.len()];
        let mut claimed_planar_faces: HashSet<usize> = HashSet::new();
        let mut part_features: Vec<PendingPartFeature> = Vec::new();

        for i in 0..inward_clusters.len() {
            if used_inward[i] {
                continue;
            }
            let mut best_partner: Option<(usize, Option<usize>)> = None;
            for j in (i + 1)..inward_clusters.len() {
                if used_inward[j] {
                    continue;
                }
                let ci = &inward_clusters[i];
                let cj = &inward_clusters[j];
                if ci.axis.dot(cj.axis).abs() < 0.998 {
                    continue;
                }
                let (small, large) = if ci.radius < cj.radius {
                    (ci, cj)
                } else {
                    (cj, ci)
                };
                if large.radius < small.radius * 1.12 {
                    continue;
                }
                let d_vec = large.axis_center.sub(small.axis_center);
                let perp = d_vec.sub(small.axis.scale(d_vec.dot(small.axis))).len();
                if perp > (0.04 * large.radius).max(0.08) {
                    continue;
                }
                // Check axial adjacency (touching ends within 1.5 mm)
                let gap_a = (large.s_min - small.s_max).abs();
                let gap_b = (small.s_min - large.s_max).abs();
                let (gap, step_s) = if gap_a <= gap_b {
                    (gap_a, 0.5 * (large.s_min + small.s_max))
                } else {
                    (gap_b, 0.5 * (small.s_min + large.s_max))
                };
                if gap > 1.5 {
                    continue;
                }

                // Look for an annular planar step face at step_s perpendicular to the bore axis
                let step_face = find_annular_step_face(
                    mesh,
                    &part_face_indices,
                    small.axis,
                    small.axis_center,
                    step_s,
                    small.radius,
                    large.radius,
                );
                if step_face.is_some() || gap < 0.2 {
                    best_partner = Some((j, step_face));
                    break;
                }
            }

            if let Some((j, step_face_idx)) = best_partner {
                used_inward[i] = true;
                used_inward[j] = true;
                let (small, large) = if inward_clusters[i].radius < inward_clusters[j].radius {
                    (&inward_clusters[i], &inward_clusters[j])
                } else {
                    (&inward_clusters[j], &inward_clusters[i])
                };

                let mut fids = small.face_ids.clone();
                fids.extend_from_slice(&large.face_ids);
                if let Some(sfi) = step_face_idx {
                    fids.push(mesh.faces[sfi].face_id);
                    claimed_planar_faces.insert(sfi);
                }
                let s_min = small.s_min.min(large.s_min);
                let s_max = small.s_max.max(large.s_max);
                let dia = 2.0 * small.radius;
                let cb_dia = 2.0 * large.radius;
                let metric = metric_fastener_label(dia);
                let base_key = if let Some(ref m) = metric {
                    format!("cbore_{}", m.to_ascii_lowercase())
                } else {
                    format!("cbore_{}", fmt_mm_tag(dia))
                };

                let mut sub_renames = Vec::new();
                for &fi in &small.face_indices {
                    sub_renames.push((fi, String::new())); // primary path
                }
                for &fi in &large.face_indices {
                    sub_renames.push((fi, "_head".into()));
                }
                if let Some(sfi) = step_face_idx {
                    sub_renames.push((sfi, "_seat".into()));
                }

                let feat = RecognizedFeature {
                    kind: FeatureKind::Counterbore,
                    path: String::new(),
                    part_id: part.part_id,
                    part_name: part.name.clone(),
                    face_ids: fids,
                    centroid: small.mid_point(),
                    axis: small.axis,
                    diameter_mm: Some(dia),
                    counterbore_diameter_mm: Some(cb_dia),
                    depth_mm: Some((s_max - s_min).max(0.0)),
                    area_mm2: small.area_mm2 + large.area_mm2,
                    metric_thread_hint: metric,
                };
                part_features.push(PendingPartFeature {
                    base_key,
                    always_index: true,
                    feature: feat,
                    sub_renames,
                });
            }
        }

        // 4. Remaining inward bores: ThroughBore vs BlindBore
        for (i, cl) in inward_clusters.iter().enumerate() {
            if used_inward[i] {
                continue;
            }
            let floor_cap = find_blind_bore_cap_face(
                mesh,
                &part_face_indices,
                cl.axis,
                cl.axis_center,
                cl.s_min,
                cl.s_max,
                cl.radius,
            );
            let kind = if let Some(cap_idx) = floor_cap {
                claimed_planar_faces.insert(cap_idx);
                FeatureKind::BlindBore
            } else {
                FeatureKind::ThroughBore
            };

            let dia = 2.0 * cl.radius;
            let metric = metric_fastener_label(dia);
            let (base_key, always_index) = if let Some(ref m) = metric {
                (format!("bore_{}", m.to_ascii_lowercase()), true)
            } else {
                (format!("bore_{}", fmt_mm_tag(dia)), false)
            };

            let mut sub_renames: Vec<(usize, String)> = cl
                .face_indices
                .iter()
                .map(|&fi| (fi, String::new()))
                .collect();
            if let Some(cap_idx) = floor_cap {
                sub_renames.push((cap_idx, "_floor".into()));
            }
            let mut fids = cl.face_ids.clone();
            if let Some(cap_idx) = floor_cap {
                fids.push(mesh.faces[cap_idx].face_id);
            }

            let feat = RecognizedFeature {
                kind,
                path: String::new(),
                part_id: part.part_id,
                part_name: part.name.clone(),
                face_ids: fids,
                centroid: cl.mid_point(),
                axis: cl.axis,
                diameter_mm: Some(dia),
                counterbore_diameter_mm: None,
                depth_mm: Some(cl.length()),
                area_mm2: cl.area_mm2,
                metric_thread_hint: metric,
            };
            part_features.push(PendingPartFeature {
                base_key,
                always_index,
                feature: feat,
                sub_renames,
            });
        }

        // 5. Outward Bosses & Shafts
        for cl in &outward_clusters {
            let dia = 2.0 * cl.radius;
            let aspect = cl.length() / dia.max(1e-3);
            let prefix = if aspect >= 1.5 { "shaft" } else { "boss" };
            let base_key = format!("{prefix}_{}", fmt_mm_tag(dia));
            let sub_renames: Vec<(usize, String)> = cl
                .face_indices
                .iter()
                .map(|&fi| (fi, String::new()))
                .collect();
            let feat = RecognizedFeature {
                kind: FeatureKind::BossOrShaft,
                path: String::new(),
                part_id: part.part_id,
                part_name: part.name.clone(),
                face_ids: cl.face_ids.clone(),
                centroid: cl.mid_point(),
                axis: cl.axis,
                diameter_mm: Some(dia),
                counterbore_diameter_mm: None,
                depth_mm: Some(cl.length()),
                area_mm2: cl.area_mm2,
                metric_thread_hint: None,
            };
            part_features.push(PendingPartFeature {
                base_key,
                always_index: false,
                feature: feat,
                sub_renames,
            });
        }

        struct DatumSpec {
            name: &'static str,
            normal: Vec3,
            extreme: f32,
            axis_coord: fn(Vec3) -> f32,
        }

        // 6. Planar Datums (`top`, `bottom`, `right`, `left`, `back`, `front`)
        let b = part.bounds;
        let datum_specs = [
            DatumSpec {
                name: "top",
                normal: Vec3::Z,
                extreme: b.max.z,
                axis_coord: |p| p.z,
            },
            DatumSpec {
                name: "bottom",
                normal: Vec3::new(0.0, 0.0, -1.0),
                extreme: b.min.z,
                axis_coord: |p| p.z,
            },
            DatumSpec {
                name: "right",
                normal: Vec3::X,
                extreme: b.max.x,
                axis_coord: |p| p.x,
            },
            DatumSpec {
                name: "left",
                normal: Vec3::new(-1.0, 0.0, 0.0),
                extreme: b.min.x,
                axis_coord: |p| p.x,
            },
            DatumSpec {
                name: "back",
                normal: Vec3::Y,
                extreme: b.max.y,
                axis_coord: |p| p.y,
            },
            DatumSpec {
                name: "front",
                normal: Vec3::new(0.0, -1.0, 0.0),
                extreme: b.min.y,
                axis_coord: |p| p.y,
            },
        ];
        for ds in datum_specs {
            let mut best: Option<(usize, f32)> = None;
            for &fidx in &part_face_indices {
                if claimed_planar_faces.contains(&fidx) {
                    continue;
                }
                let f = &mesh.faces[fidx];
                if f.kind != SurfaceKind::Plane || f.area_mm2 < 1e-2 {
                    continue;
                }
                if f.normal.dot(ds.normal) < 0.98 {
                    continue;
                }
                if ((ds.axis_coord)(f.centroid) - ds.extreme).abs() > 0.15 {
                    continue;
                }
                if best.is_none_or(|(_, area)| f.area_mm2 > area) {
                    best = Some((fidx, f.area_mm2));
                }
            }
            if let Some((fidx, _)) = best {
                claimed_planar_faces.insert(fidx);
                let f = &mesh.faces[fidx];
                let feat = RecognizedFeature {
                    kind: FeatureKind::DatumPlane,
                    path: String::new(),
                    part_id: part.part_id,
                    part_name: part.name.clone(),
                    face_ids: vec![f.face_id],
                    centroid: f.centroid,
                    axis: ds.normal,
                    diameter_mm: None,
                    counterbore_diameter_mm: None,
                    depth_mm: None,
                    area_mm2: f.area_mm2,
                    metric_thread_hint: None,
                };
                part_features.push(PendingPartFeature {
                    base_key: ds.name.to_string(),
                    always_index: false,
                    feature: feat,
                    sub_renames: vec![(fidx, String::new())],
                });
            }
        }

        // 7. Recessed Pockets (+Z planar floors strictly below max_z surrounded by upward walls)
        let emap = part_edge_faces.get(&part.part_id);
        for &fidx in &part_face_indices {
            if claimed_planar_faces.contains(&fidx) {
                continue;
            }
            let f = &mesh.faces[fidx];
            if f.kind != SurfaceKind::Plane || f.area_mm2 < 0.25 {
                continue;
            }
            if f.normal.z < 0.98 {
                continue;
            }
            let z_floor = f.centroid.z;
            if z_floor >= b.max.z - 0.25 || z_floor <= b.min.z + 0.05 {
                continue;
            }
            // Check boundary adjacency: at least 60% of boundary perimeter adjoins faces extending ABOVE z_floor!
            let is_recessed = if let (Some(tris), Some(emap)) = (face_tris.get(&f.face_id), emap) {
                let mut face_edge_counts: HashMap<(PosKey, PosKey), (u32, f32)> = HashMap::new();
                for &[p0, p1, p2] in tris {
                    for (pa, pb) in [(p0, p1), (p1, p2), (p2, p0)] {
                        let ka = quantize(pa);
                        let kb = quantize(pb);
                        let ek = if ka < kb { (ka, kb) } else { (kb, ka) };
                        let len = pb.sub(pa).len();
                        let e = face_edge_counts.entry(ek).or_insert((0, len));
                        e.0 += 1;
                    }
                }
                let mut total_bnd_len = 0.0f32;
                let mut up_wall_len = 0.0f32;
                for (ek, (cnt, len)) in face_edge_counts {
                    if cnt != 1 {
                        continue; // internal diagonal of this planar face
                    }
                    total_bnd_len += len;
                    if let Some(adj_fids) = emap.get(&ek) {
                        let has_up_wall = adj_fids.iter().any(|&afid| {
                            afid != f.face_id
                                && face_z_range
                                    .get(&afid)
                                    .is_some_and(|&(_, zmax)| zmax > z_floor + 0.25)
                        });
                        if has_up_wall {
                            up_wall_len += len;
                        }
                    }
                }
                total_bnd_len > 1e-3 && (up_wall_len / total_bnd_len) >= 0.60
            } else {
                false
            };

            if is_recessed {
                claimed_planar_faces.insert(fidx);
                let feat = RecognizedFeature {
                    kind: FeatureKind::Pocket,
                    path: String::new(),
                    part_id: part.part_id,
                    part_name: part.name.clone(),
                    face_ids: vec![f.face_id],
                    centroid: f.centroid,
                    axis: Vec3::Z,
                    diameter_mm: None,
                    counterbore_diameter_mm: None,
                    depth_mm: Some((b.max.z - z_floor).max(0.0)),
                    area_mm2: f.area_mm2,
                    metric_thread_hint: None,
                };
                part_features.push(PendingPartFeature {
                    base_key: "pocket".into(),
                    always_index: true,
                    feature: feat,
                    sub_renames: vec![(fidx, String::new())],
                });
            }
        }

        // 8. Deterministic sorting & semantic path assignment per base_key within this part
        let mut grouped: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        for (idx, pf) in part_features.iter().enumerate() {
            grouped.entry(pf.base_key.clone()).or_default().push(idx);
        }

        for (base_key, mut indices) in grouped {
            indices.sort_by(|&a, &b| {
                let ca = part_features[a].feature.centroid;
                let cb = part_features[b].feature.centroid;
                let qa = (
                    (ca.x * 10.0).round() as i64,
                    (ca.y * 10.0).round() as i64,
                    (ca.z * 10.0).round() as i64,
                );
                let qb = (
                    (cb.x * 10.0).round() as i64,
                    (cb.y * 10.0).round() as i64,
                    (cb.z * 10.0).round() as i64,
                );
                qa.cmp(&qb)
            });

            let count = indices.len();
            for (slot, fi) in indices.into_iter().enumerate() {
                let always_idx = part_features[fi].always_index;
                let auto_path = if count > 1 || always_idx {
                    format!("{}.{base_key}[{slot}]", part.name)
                } else {
                    format!("{}.{base_key}", part.name)
                };

                // If primary face already carries a meaningful semantic path, preserve it in the feature report!
                let existing_meaningful = part_features[fi]
                    .sub_renames
                    .first()
                    .map(|&(fidx, _)| mesh.faces[fidx].path.as_str())
                    .filter(|p| !is_unnamed_or_generic_face(Some(p)))
                    .map(String::from);

                let final_path = existing_meaningful.unwrap_or_else(|| auto_path.clone());
                part_features[fi].feature.path = final_path;

                if let Some(ref mut rmap) = renames_out {
                    for &(fidx, ref suffix) in &part_features[fi].sub_renames {
                        if is_unnamed_or_generic_face(Some(&mesh.faces[fidx].path)) {
                            let target_path = if suffix.is_empty() {
                                auto_path.clone()
                            } else {
                                format!("{auto_path}{suffix}")
                            };
                            rmap.entry(fidx).or_insert(target_path);
                        }
                    }
                }
            }
        }

        // Accumulate into report
        for pf in part_features {
            let feat = pf.feature;
            match feat.kind {
                FeatureKind::ThroughBore | FeatureKind::BlindBore => report.bores += 1,
                FeatureKind::Counterbore => {
                    report.bores += 1;
                    report.counterbores += 1;
                }
                FeatureKind::BossOrShaft => report.bosses += 1,
                FeatureKind::DatumPlane => report.datums += 1,
                FeatureKind::Pocket => report.pockets += 1,
            }
            report.features.push(feat);
        }
    }

    report.preserved_faces = mesh
        .faces
        .iter()
        .filter(|f| !is_unnamed_or_generic_face(Some(&f.path)))
        .count();
    report
}

/// Recover exact 3D cylinder axis center, inward/outward orientation, axial span, and angular sweep
/// for ANY cylindrical face (full 360°, 180° SolidWorks split half, or partial arc!).
fn analyze_cylindrical_face(
    face_idx: usize,
    face_id: u32,
    part_id: u32,
    radius: f32,
    axis: Vec3,
    area_mm2: f32,
    tris: &[[Vec3; 3]],
) -> Option<CylFaceGeom> {
    if tris.is_empty() || radius <= 1e-4 {
        return None;
    }
    let ax = canonical_axis_f32(axis);
    let (u, v) = ortho_basis(ax);
    let r = radius as f64;

    let mut votes_in: Vec<(f64, f64, f64)> = Vec::with_capacity(tris.len());
    let mut votes_out: Vec<(f64, f64, f64)> = Vec::with_capacity(tris.len());
    let mut s_min = f32::INFINITY;
    let mut s_max = f32::NEG_INFINITY;

    for &[p0, p1, p2] in tris {
        for p in [p0, p1, p2] {
            let s = p.dot(ax);
            s_min = s_min.min(s);
            s_max = s_max.max(s);
        }
        let cross = p1.sub(p0).cross(p2.sub(p0));
        let area2 = cross.len();
        if area2 < 1e-8 {
            continue;
        }
        let n_geo = cross.scale(1.0 / area2);
        let n_rad_raw = n_geo.sub(ax.scale(n_geo.dot(ax)));
        if n_rad_raw.len_sq() < 1e-6 {
            continue;
        }
        let n_rad = n_rad_raw.normalize();
        let w = area2 as f64;
        // Pick midpoint of the triangle projected onto the cylinder chord, or vertex p0
        let pm = p0.add(p1).add(p2).scale(1.0 / 3.0);
        let pu = pm.dot(u) as f64;
        let pv = pm.dot(v) as f64;
        let nu = n_rad.dot(u) as f64;
        let nv = n_rad.dot(v) as f64;
        votes_in.push((pu + r * nu, pv + r * nv, w));
        votes_out.push((pu - r * nu, pv - r * nv, w));
    }

    if votes_in.is_empty() {
        return None;
    }

    let mean_and_spread = |votes: &[(f64, f64, f64)]| -> (f64, f64, f64) {
        let mut sw = 0.0;
        let mut sx = 0.0;
        let mut sy = 0.0;
        for &(x, y, w) in votes {
            sx += x * w;
            sy += y * w;
            sw += w;
        }
        let mx = sx / sw.max(1e-12);
        let my = sy / sw.max(1e-12);
        let mut var = 0.0;
        for &(x, y, w) in votes {
            let dx = x - mx;
            let dy = y - my;
            var += (dx * dx + dy * dy) * w;
        }
        (mx, my, var / sw.max(1e-12))
    };

    let (ix, iy, var_in) = mean_and_spread(&votes_in);
    let (ox, oy, var_out) = mean_and_spread(&votes_out);

    let (cx, cy, is_inward) = if var_in < var_out {
        (ix, iy, true)
    } else {
        (ox, oy, false)
    };

    // Compute exact angular coverage around (cx, cy)
    let mut angles: Vec<f64> = Vec::with_capacity(tris.len());
    for &[p0, p1, p2] in tris {
        let pm = p0.add(p1).add(p2).scale(1.0 / 3.0);
        let dx = pm.dot(u) as f64 - cx;
        let dy = pm.dot(v) as f64 - cy;
        angles.push(dy.atan2(dx));
    }
    angles.sort_by(|a, b| a.total_cmp(b));
    let mut max_gap = 0.0f64;
    for i in 0..angles.len() {
        let g = if i + 1 < angles.len() {
            angles[i + 1] - angles[i]
        } else {
            angles[0] + TAU - angles[i]
        };
        max_gap = max_gap.max(g);
    }
    let angular_span_rad = (TAU - max_gap).clamp(0.0, TAU) as f32;

    let s_mid = 0.5 * (s_min + s_max);
    let axis_center = u
        .scale(cx as f32)
        .add(v.scale(cy as f32))
        .add(ax.scale(s_mid));

    Some(CylFaceGeom {
        face_idx,
        face_id,
        part_id,
        radius,
        axis: ax,
        axis_center,
        s_min,
        s_max,
        is_inward,
        angular_span_rad,
        area_mm2,
    })
}

fn cluster_split_cylinders(geoms: Vec<CylFaceGeom>) -> Vec<CylCluster> {
    let mut clusters: Vec<CylCluster> = Vec::new();
    for g in geoms {
        let mut matched = None;
        for (ci, cl) in clusters.iter().enumerate() {
            if cl.part_id != g.part_id || cl.is_inward != g.is_inward {
                continue;
            }
            if cl.axis.dot(g.axis).abs() < 0.998 {
                continue;
            }
            if (cl.radius - g.radius).abs() > (0.015 * cl.radius).max(0.04) {
                continue;
            }
            let d = g.axis_center.sub(cl.axis_center);
            let perp = d.sub(cl.axis.scale(d.dot(cl.axis))).len();
            if perp > (0.03 * cl.radius).max(0.06) {
                continue;
            }
            if g.s_max < cl.s_min - 0.1 || cl.s_max < g.s_min - 0.1 {
                continue;
            }
            matched = Some(ci);
            break;
        }
        if let Some(ci) = matched {
            let cl = &mut clusters[ci];
            cl.face_indices.push(g.face_idx);
            cl.face_ids.push(g.face_id);
            cl.s_min = cl.s_min.min(g.s_min);
            cl.s_max = cl.s_max.max(g.s_max);
            cl.total_angle_rad = (cl.total_angle_rad + g.angular_span_rad).min(TAU as f32);
            cl.area_mm2 += g.area_mm2;
        } else {
            clusters.push(CylCluster {
                part_id: g.part_id,
                face_indices: vec![g.face_idx],
                face_ids: vec![g.face_id],
                radius: g.radius,
                axis: g.axis,
                axis_center: g.axis_center,
                s_min: g.s_min,
                s_max: g.s_max,
                is_inward: g.is_inward,
                total_angle_rad: g.angular_span_rad,
                area_mm2: g.area_mm2,
            });
        }
    }
    clusters
}

fn find_annular_step_face(
    mesh: &SceneMesh,
    part_face_indices: &[usize],
    axis: Vec3,
    axis_center: Vec3,
    step_s: f32,
    r_small: f32,
    r_large: f32,
) -> Option<usize> {
    let expected_area = std::f32::consts::PI * (r_large * r_large - r_small * r_small);
    let mut best: Option<(usize, f32)> = None;
    for &fidx in part_face_indices {
        let f = &mesh.faces[fidx];
        if f.kind != SurfaceKind::Plane {
            continue;
        }
        if f.normal.dot(axis).abs() < 0.98 {
            continue;
        }
        let fs = f.centroid.dot(axis);
        if (fs - step_s).abs() > 0.35 {
            continue;
        }
        let d = f.centroid.sub(axis_center);
        let perp = d.sub(axis.scale(d.dot(axis))).len();
        if perp > r_large * 0.6 {
            continue;
        }
        if f.area_mm2 < expected_area * 0.35 || f.area_mm2 > expected_area * 2.2 {
            continue;
        }
        let err = (f.area_mm2 - expected_area).abs();
        if best.is_none_or(|(_, e)| err < e) {
            best = Some((fidx, err));
        }
    }
    best.map(|(i, _)| i)
}

fn find_blind_bore_cap_face(
    mesh: &SceneMesh,
    part_face_indices: &[usize],
    axis: Vec3,
    axis_center: Vec3,
    s_min: f32,
    s_max: f32,
    radius: f32,
) -> Option<usize> {
    let disk_area = std::f32::consts::PI * radius * radius;
    for &fidx in part_face_indices {
        let f = &mesh.faces[fidx];
        if f.kind != SurfaceKind::Plane {
            continue;
        }
        let nd = f.normal.dot(axis);
        if nd.abs() < 0.98 {
            continue;
        }
        let fs = f.centroid.dot(axis);
        let at_min = (fs - s_min).abs() < 0.2 && nd > 0.98;
        let at_max = (fs - s_max).abs() < 0.2 && nd < -0.98;
        if !at_min && !at_max {
            continue;
        }
        let d = f.centroid.sub(axis_center);
        let perp = d.sub(axis.scale(d.dot(axis))).len();
        if perp > radius * 0.45 {
            continue;
        }
        if f.area_mm2 >= disk_area * 0.60 && f.area_mm2 <= disk_area * 1.45 {
            return Some(fidx);
        }
    }
    None
}

fn metric_fastener_label(diameter_mm: f32) -> Option<String> {
    let d = diameter_mm;
    let label = if (2.00..=2.45).contains(&d) {
        "M2"
    } else if (2.50..=2.90).contains(&d) {
        "M2.5"
    } else if (2.95..=3.65).contains(&d) {
        "M3"
    } else if (3.95..=4.85).contains(&d) {
        "M4"
    } else if (4.95..=5.85).contains(&d) {
        "M5"
    } else if (5.95..=7.05).contains(&d) {
        "M6"
    } else if (7.95..=9.25).contains(&d) {
        "M8"
    } else if (9.95..=11.25).contains(&d) {
        "M10"
    } else if (11.95..=14.05).contains(&d) {
        "M12"
    } else {
        return None;
    };
    Some(label.to_string())
}

fn fmt_mm_tag(diameter_mm: f32) -> String {
    let rounded = diameter_mm.round();
    if diameter_mm >= 10.0 || (diameter_mm - rounded).abs() < 0.22 {
        format!("{}mm", rounded as i32)
    } else {
        format!("{:.1}mm", diameter_mm).replace('.', "_")
    }
}
