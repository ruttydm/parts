//! Detect inward cylindrical faces, resolve fit tolerances and group repeated bores.

use parts_geom::{MeshBvh, PartKind, SceneMesh, SurfaceKind, Vec3};
use parts_lang::PartDoc;
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(super) enum AxisDir {
    X,
    Y,
    Z,
}

impl AxisDir {
    fn from_vec(v: Vec3) -> Self {
        let ax = v.x.abs();
        let ay = v.y.abs();
        let az = v.z.abs();
        if az >= ax && az >= ay {
            Self::Z
        } else if ay >= ax {
            Self::Y
        } else {
            Self::X
        }
    }

    pub(super) fn unit(self) -> Vec3 {
        match self {
            Self::X => Vec3::X,
            Self::Y => Vec3::Y,
            Self::Z => Vec3::Z,
        }
    }

    pub(super) fn ortho_basis(self) -> (Vec3, Vec3) {
        match self {
            Self::X => (Vec3::Y, Vec3::Z),
            Self::Y => (Vec3::X, Vec3::Z),
            Self::Z => (Vec3::X, Vec3::Y),
        }
    }
}

#[derive(Debug, Clone)]
pub(super) struct DetectedBore {
    face_path: String,
    pub(super) axis: AxisDir,
    pub(super) radius_mm: f32,
    pub(super) center: Vec3,
    pub(super) axial_min: f32,
    pub(super) axial_max: f32,
    is_thru: bool,
    tolerance: Option<String>,
    fit_code: Option<String>,
}

#[derive(Debug, Clone)]
pub(super) struct BoreGroup {
    pub(super) axis: AxisDir,
    pub(super) diameter_mm: f32,
    count: usize,
    pub(super) tolerance: Option<String>,
    fit_code: Option<String>,
    pub(super) callout_text: String,
    pub(super) primary_bore: DetectedBore,
    is_primary_bearing: bool,
}

pub(super) fn extract_inward_bores(
    doc: &PartDoc,
    mesh: &SceneMesh,
    bvh: &MeshBvh,
) -> Vec<DetectedBore> {
    let all_bought = !mesh.parts.is_empty()
        && mesh
            .parts
            .iter()
            .all(|p| matches!(p.kind, PartKind::Bought { .. }));

    // Index triangle indices by face_id in one linear pass
    let mut face_tris: HashMap<u32, Vec<[u32; 3]>> = HashMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let fid = mesh.vertices[tri[0] as usize].face_id;
        face_tris.entry(fid).or_default().push(*tri);
    }

    struct RawCandidate {
        part_id: u32,
        face_path: String,
        axis: AxisDir,
        radius: f32,
        u_center: f32,
        v_center: f32,
        z_min: f32,
        z_max: f32,
        angle_mask: u16,
    }

    let mut candidates: Vec<RawCandidate> = Vec::new();

    for face in &mesh.faces {
        if !all_bought && face.is_bought {
            continue;
        }
        let SurfaceKind::Cylinder { radius, axis } = face.kind else {
            continue;
        };
        if !radius.is_finite() || radius < 0.4 {
            continue;
        }
        let Some(tris) = face_tris.get(&face.face_id) else {
            continue;
        };
        if tris.len() < 4 {
            continue;
        }

        let axis_dir = AxisDir::from_vec(axis);
        let a = axis_dir.unit();
        let (e1, e2) = axis_dir.ortho_basis();

        let mut in_pts: Vec<(f32, f32)> = Vec::with_capacity(tris.len());
        let mut out_pts: Vec<(f32, f32)> = Vec::with_capacity(tris.len());
        let mut raw_uv: Vec<(f32, f32)> = Vec::with_capacity(tris.len());
        let mut z_min = f32::INFINITY;
        let mut z_max = f32::NEG_INFINITY;

        for &[i0, i1, i2] in tris {
            let p0 = Vec3::from_array(mesh.vertices[i0 as usize].pos);
            let p1 = Vec3::from_array(mesh.vertices[i1 as usize].pos);
            let p2 = Vec3::from_array(mesh.vertices[i2 as usize].pos);
            let cross = p1.sub(p0).cross(p2.sub(p0));
            let area2 = cross.len();
            if area2 < 1e-7 {
                continue;
            }
            let n = cross.scale(1.0 / area2);
            let n_perp_raw = n.sub(a.scale(n.dot(a)));
            let n_perp_len = n_perp_raw.len();
            if n_perp_len < 0.25 {
                continue;
            }
            let n_perp = n_perp_raw.scale(1.0 / n_perp_len);
            let c = p0.add(p1).add(p2).scale(1.0 / 3.0);

            for p in [p0, p1, p2] {
                let zp = p.dot(a);
                z_min = z_min.min(zp);
                z_max = z_max.max(zp);
            }

            let pu = c.dot(e1);
            let pv = c.dot(e2);
            let nu = n_perp.dot(e1);
            let nv = n_perp.dot(e2);

            raw_uv.push((pu, pv));
            in_pts.push((pu + nu * radius, pv + nv * radius));
            out_pts.push((pu - nu * radius, pv - nv * radius));
        }

        if in_pts.len() < 4 || !z_min.is_finite() || (z_max - z_min) < 0.2 {
            continue;
        }

        let (in_u, in_v, in_rms) = mean_and_rms_2d(&in_pts);
        let (_, _, out_rms) = mean_and_rms_2d(&out_pts);

        // Inward bore: `P + R * N_perp` collapses tightly to the bore axis centerline
        if in_rms >= out_rms || in_rms > radius * 0.38 + 0.30 {
            continue;
        }

        let mut angle_mask: u16 = 0;
        for &(pu, pv) in &raw_uv {
            let ang = (pv - in_v).atan2(pu - in_u);
            let norm = if ang < 0.0 {
                ang + std::f32::consts::TAU
            } else {
                ang
            };
            let bin = ((norm / std::f32::consts::TAU) * 16.0).floor() as usize % 16;
            angle_mask |= 1u16 << bin;
        }

        candidates.push(RawCandidate {
            part_id: face.part_id,
            face_path: face.path.clone(),
            axis: axis_dir,
            radius,
            u_center: in_u,
            v_center: in_v,
            z_min,
            z_max,
            angle_mask,
        });
    }

    // Merge co-axial split cylindrical bore faces on the same part before checking angular coverage
    let mut merged: Vec<RawCandidate> = Vec::new();
    for cand in candidates {
        if let Some(existing) = merged.iter_mut().find(|m| {
            m.part_id == cand.part_id
                && m.axis == cand.axis
                && (m.radius - cand.radius).abs() < 0.08
                && (m.u_center - cand.u_center).hypot(m.v_center - cand.v_center) < 0.35
        }) {
            existing.z_min = existing.z_min.min(cand.z_min);
            existing.z_max = existing.z_max.max(cand.z_max);
            existing.angle_mask |= cand.angle_mask;
            if cand.face_path.len() < existing.face_path.len() {
                existing.face_path = cand.face_path;
            }
        } else {
            merged.push(cand);
        }
    }

    let mut bores: Vec<DetectedBore> = Vec::new();
    for cand in merged {
        // Require >= 200 degrees angular coverage (9/16 bins) to exclude 90 deg concave pocket fillets!
        if cand.angle_mask.count_ones() < 9 {
            continue;
        }

        let a = cand.axis.unit();
        let (e1, e2) = cand.axis.ortho_basis();
        let z_mid = 0.5 * (cand.z_min + cand.z_max);
        let center = e1
            .scale(cand.u_center)
            .add(e2.scale(cand.v_center))
            .add(a.scale(z_mid));

        // Physically probe THRU vs BLIND along bore centerline against own part in BVH
        let is_thru =
            probe_bore_is_thru(bvh, cand.part_id, center, a, cand.z_min, cand.z_max, z_mid);

        let diameter_mm = cand.radius * 2.0;
        let (fit_code, tolerance) = detect_bore_tolerance(doc, &cand.face_path, diameter_mm);

        bores.push(DetectedBore {
            face_path: cand.face_path,
            axis: cand.axis,
            radius_mm: cand.radius,
            center,
            axial_min: cand.z_min,
            axial_max: cand.z_max,
            is_thru,
            tolerance,
            fit_code,
        });
    }

    bores
}

fn mean_and_rms_2d(pts: &[(f32, f32)]) -> (f32, f32, f32) {
    let n = pts.len().max(1) as f64;
    let mut su = 0.0_f64;
    let mut sv = 0.0_f64;
    for &(u, v) in pts {
        su += u as f64;
        sv += v as f64;
    }
    let mu = su / n;
    let mv = sv / n;
    let mut var = 0.0_f64;
    for &(u, v) in pts {
        let du = u as f64 - mu;
        let dv = v as f64 - mv;
        var += du * du + dv * dv;
    }
    (mu as f32, mv as f32, (var / n).sqrt() as f32)
}

fn probe_bore_is_thru(
    bvh: &MeshBvh,
    part_id: u32,
    center: Vec3,
    axis: Vec3,
    z_min: f32,
    z_max: f32,
    _z_mid: f32,
) -> bool {
    let half_span = ((z_max - z_min) * 0.5).max(0.2);
    // A genuine blind hole has a solid floor of the same part closing the bore right at
    // `z_min` or `z_max` (within ~1.2 mm past the cylinder end). A through-wall aperture into a
    // hollow enclosure (e.g. fan intake wall) is open immediately past both ends.
    let t_lo = (half_span - 0.15).max(0.05);
    let t_hi = half_span + 1.25;

    let floor_pos = bvh
        .ray_hits_all(center, axis, t_lo, t_hi)
        .iter()
        .any(|h| h.part_id == part_id);
    let floor_neg = bvh
        .ray_hits_all(center, axis.scale(-1.0), t_lo, t_hi)
        .iter()
        .any(|h| h.part_id == part_id);

    !(floor_pos || floor_neg)
}

fn detect_bore_tolerance(
    doc: &PartDoc,
    face_path: &str,
    diameter_mm: f32,
) -> (Option<String>, Option<String>) {
    let path_l = face_path.to_ascii_lowercase();
    let short_name = path_l.rsplit('.').next().unwrap_or(&path_l);

    // 1. Check params & source lines for explicit ISO 286 fit codes (e.g. `H7/g6`, `H7/h6`, `H7`)
    let iso_codes = [
        "H7/g6", "H7/h6", "H7/k6", "H7/p6", "H7/js6", "H8/f7", "H7/f7", "H7", "H8", "H6",
    ];

    // Check matching parameter label first (most specific: e.g. `param bore_d = 20.0 mm ... "H7/g6 bearing bore Ø"`)
    for p in &doc.params {
        if (p.value - diameter_mm).abs() <= 0.15 {
            for code in iso_codes {
                if p.label.contains(code) {
                    return (
                        Some(code.to_string()),
                        iso286_hole_deviation(code, diameter_mm),
                    );
                }
            }
        }
    }

    // Check source lines mentioning this face_path or short_name for ISO 286 codes
    for line in doc.source.lines() {
        let line_l = line.to_ascii_lowercase();
        let mentions_face =
            line_l.contains(&path_l) || (short_name.len() >= 4 && line_l.contains(short_name));
        if mentions_face {
            for code in iso_codes {
                if line.contains(code) {
                    return (
                        Some(code.to_string()),
                        iso286_hole_deviation(code, diameter_mm),
                    );
                }
            }
        }
    }

    // Check `must_rules` for `fit(... in <face>, gap: lo..hi mm)`
    for rule in &doc.must_rules {
        let raw_l = rule.raw.to_ascii_lowercase();
        if (raw_l.contains(&path_l) || (short_name.len() >= 4 && raw_l.contains(short_name)))
            && let Some(gap_idx) = raw_l.find("gap:")
        {
            let rest = &rule.raw[gap_idx + 4..];
            if let Some((lo, hi)) = parse_range_mm(rest) {
                return (None, Some(format!("(+{hi:.2} / +{lo:.2})")));
            }
        }
    }

    (None, None)
}

fn parse_range_mm(s: &str) -> Option<(f32, f32)> {
    let trimmed = s.trim();
    let dots = trimmed.find("..")?;
    let a = trimmed[..dots].trim().parse::<f32>().ok()?;
    let after = trimmed[dots + 2..].trim();
    let end = after
        .find(|c: char| !c.is_ascii_digit() && c != '.' && c != '-' && c != '+')
        .unwrap_or(after.len());
    let b = after[..end].trim().parse::<f32>().ok()?;
    Some((a.min(b), a.max(b)))
}

/// ISO 286-2 hole fundamental/upper-lower deviation string for standard H6/H7/H8 grades.
fn iso286_hole_deviation(code: &str, d_mm: f32) -> Option<String> {
    let upper_mm = if code.starts_with("H7") {
        if d_mm <= 3.0 {
            0.010
        } else if d_mm <= 6.0 {
            0.012
        } else if d_mm <= 10.0 {
            0.015
        } else if d_mm <= 18.0 {
            0.018
        } else if d_mm <= 30.0 {
            0.021
        } else if d_mm <= 50.0 {
            0.025
        } else if d_mm <= 80.0 {
            0.030
        } else {
            0.035
        }
    } else if code.starts_with("H8") {
        if d_mm <= 6.0 {
            0.018
        } else if d_mm <= 10.0 {
            0.022
        } else if d_mm <= 18.0 {
            0.027
        } else if d_mm <= 30.0 {
            0.033
        } else if d_mm <= 50.0 {
            0.039
        } else {
            0.046
        }
    } else if code.starts_with("H6") {
        if d_mm <= 6.0 {
            0.008
        } else if d_mm <= 10.0 {
            0.009
        } else if d_mm <= 18.0 {
            0.011
        } else if d_mm <= 30.0 {
            0.013
        } else {
            0.016
        }
    } else {
        return None;
    };
    Some(format!("(+{upper_mm:.3} / 0.000)"))
}

pub(super) fn group_bores(bores: &[DetectedBore]) -> Vec<BoreGroup> {
    #[derive(PartialEq, Eq, Hash)]
    struct GroupKey {
        axis: AxisDir,
        dia_q: i32,
        is_thru: bool,
        fit_code: Option<String>,
        tolerance: Option<String>,
    }

    let mut buckets: HashMap<GroupKey, Vec<DetectedBore>> = HashMap::new();
    for b in bores {
        let dia = b.radius_mm * 2.0;
        let key = GroupKey {
            axis: b.axis,
            dia_q: (dia * 20.0).round() as i32, // 0.05 mm quantization
            is_thru: b.is_thru,
            fit_code: b.fit_code.clone(),
            tolerance: b.tolerance.clone(),
        };
        buckets.entry(key).or_default().push(b.clone());
    }

    let mut groups: Vec<BoreGroup> = Vec::with_capacity(buckets.len());
    for (_, mut list) in buckets {
        // Pick deterministic representative bore (prefer upper-rightmost for crisp outward leader)
        list.sort_by(|a, b| {
            b.center
                .x
                .total_cmp(&a.center.x)
                .then_with(|| b.center.y.total_cmp(&a.center.y))
                .then_with(|| b.center.z.total_cmp(&a.center.z))
        });

        // Deduplicate nearly co-axial bores belonging to stacked parts (e.g. sheet flange hole aligned over CNC mount hole)
        let mut distinct: Vec<DetectedBore> = Vec::new();
        for b in list {
            let (e1, e2) = b.axis.ortho_basis();
            let bu = b.center.dot(e1);
            let bv = b.center.dot(e2);
            let already = distinct.iter().any(|d| {
                let du = d.center.dot(e1);
                let dv = d.center.dot(e2);
                (bu - du).hypot(bv - dv) < 0.5
            });
            if !already {
                distinct.push(b);
            }
        }

        let count = distinct.len();
        let rep = distinct[0].clone();
        let dia = rep.radius_mm * 2.0;
        let depth_mm = (rep.axial_max - rep.axial_min).max(0.1);
        let path_l = rep.face_path.to_ascii_lowercase();
        let is_primary_bearing = rep.fit_code.is_some()
            || path_l.contains("bearing")
            || path_l.contains("seat")
            || path_l.contains("pivot")
            || path_l.contains("intake");

        let qty_prefix = if count > 1 {
            format!("{count}x ")
        } else {
            String::new()
        };
        let depth_suffix = if rep.is_thru {
            " THRU".to_string()
        } else {
            format!(" DEPTH {depth_mm:.1}")
        };

        let callout_text = match (&rep.fit_code, &rep.tolerance) {
            (Some(code), Some(tol)) => format!("{qty_prefix}Dia {dia:.2} {code} {tol}"),
            (Some(code), None) => format!("{qty_prefix}Dia {dia:.2} {code}{depth_suffix}"),
            (None, Some(tol)) => format!("{qty_prefix}Dia {dia:.2} {tol}{depth_suffix}"),
            (None, None) => format!("{qty_prefix}Dia {dia:.2}{depth_suffix}"),
        };

        groups.push(BoreGroup {
            axis: rep.axis,
            diameter_mm: dia,
            count,
            tolerance: rep.tolerance.clone(),
            fit_code: rep.fit_code.clone(),
            callout_text,
            primary_bore: rep,
            is_primary_bearing,
        });
    }

    // Rank primary precision/bearing bore first, then by largest diameter, then by quantity
    groups.sort_by(|a, b| {
        b.fit_code
            .is_some()
            .cmp(&a.fit_code.is_some())
            .then_with(|| b.is_primary_bearing.cmp(&a.is_primary_bearing))
            .then_with(|| b.diameter_mm.total_cmp(&a.diameter_mm))
            .then_with(|| b.count.cmp(&a.count))
            .then_with(|| a.callout_text.cmp(&b.callout_text))
    });

    groups
}
