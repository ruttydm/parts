use parts_geom::{PartKind, SceneMesh, StressZone, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

/// Six axis-aligned canonical print build orientations for strength & support optimization.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BuildOrientation {
    UprightPosZ,
    FlippedNegZ,
    SidePosX,
    SideNegX,
    SidePosY,
    SideNegY,
}

impl BuildOrientation {
    pub const ALL: [BuildOrientation; 6] = [
        BuildOrientation::UprightPosZ,
        BuildOrientation::FlippedNegZ,
        BuildOrientation::SidePosX,
        BuildOrientation::SideNegX,
        BuildOrientation::SidePosY,
        BuildOrientation::SideNegY,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::UprightPosZ => "Upright (+Z)",
            Self::FlippedNegZ => "Flipped (-Z)",
            Self::SidePosX => "Side (+X)",
            Self::SideNegX => "Side (-X)",
            Self::SidePosY => "Side (+Y)",
            Self::SideNegY => "Side (-Y)",
        }
    }

    /// Euler rotation `[rx, ry, rz]` in degrees that aligns `self.up_axis()` with build-plate `+Z`.
    pub fn rotation_deg(self) -> [f32; 3] {
        match self {
            Self::UprightPosZ => [0.0, 0.0, 0.0],
            Self::FlippedNegZ => [180.0, 0.0, 0.0],
            Self::SidePosX => [0.0, -90.0, 0.0],
            Self::SideNegX => [0.0, 90.0, 0.0],
            Self::SidePosY => [90.0, 0.0, 0.0],
            Self::SideNegY => [-90.0, 0.0, 0.0],
        }
    }

    /// Model-space unit vector that points vertically upward (`+Z_build`) in this orientation.
    pub fn up_axis(self) -> Vec3 {
        match self {
            Self::UprightPosZ => Vec3::new(0.0, 0.0, 1.0),
            Self::FlippedNegZ => Vec3::new(0.0, 0.0, -1.0),
            Self::SidePosX => Vec3::new(1.0, 0.0, 0.0),
            Self::SideNegX => Vec3::new(-1.0, 0.0, 0.0),
            Self::SidePosY => Vec3::new(0.0, 1.0, 0.0),
            Self::SideNegY => Vec3::new(0.0, -1.0, 0.0),
        }
    }

    fn rotation_phrase(self) -> &'static str {
        match self {
            Self::UprightPosZ => "Keep Upright (+Z)",
            Self::FlippedNegZ => "Flip 180° around X (Flipped -Z)",
            Self::SidePosX => "Rotate -90° around Y (Side +X)",
            Self::SideNegX => "Rotate +90° around Y (Side -X)",
            Self::SidePosY => "Rotate +90° around X (Side +Y)",
            Self::SideNegY => "Rotate -90° around X (Side -Y)",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OrientationCandidate {
    pub orientation: BuildOrientation,
    pub z_strength_score: f32,
    pub overhang_area_mm2: f32,
    pub bed_contact_area_mm2: f32,
    pub height_mm: f32,
    pub composite_score: f32,
    pub rationale: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OrientationRecommendation {
    pub current: OrientationCandidate,
    pub recommended: OrientationCandidate,
    pub candidates: Vec<OrientationCandidate>,
    pub should_reorient: bool,
    pub summary: String,
}

#[derive(Clone, Copy)]
struct EvalTri {
    p: [Vec3; 3],
    normal: Vec3,
    area: f32,
}

struct RawMetrics {
    orientation: BuildOrientation,
    z_strength_score: f32,
    overhang_area_mm2: f32,
    bed_contact_area_mm2: f32,
    height_mm: f32,
    total_area_mm2: f32,
}

/// Evaluate all 6 canonical build orientations against printed mesh geometry and FEA `StressZone`s.
///
/// Penalizes orientations where peak tensile stress runs along the weak interlayer `up` axis
/// (Z-delamination risk), rewards orientations where tensile stress runs in strong XY filament
/// layers, and balances unsupported overhang area (`dot(n, -up) > cos(42°)`), flat bed contact
/// (`dot(n, -up) > 0.96` near min height), and build height.
pub fn recommend_orientation(
    mesh: &SceneMesh,
    stress_zones: &[StressZone],
) -> OrientationRecommendation {
    let printed_ids: HashSet<u32> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .map(|p| p.part_id)
        .collect();
    let use_all = printed_ids.is_empty();

    let mut tris: Vec<EvalTri> = Vec::new();
    let mut total_area_mm2 = 0.0_f32;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if !use_all && !printed_ids.contains(&v0.part_id) {
            continue;
        }
        let p0 = Vec3::from_array(v0.pos);
        let p1 = Vec3::from_array(mesh.vertices[tri[1] as usize].pos);
        let p2 = Vec3::from_array(mesh.vertices[tri[2] as usize].pos);
        let cross = p1.sub(p0).cross(p2.sub(p0));
        let len = cross.len();
        if len < 1e-6 {
            continue;
        }
        let area = 0.5 * len;
        let normal = cross.scale(1.0 / len);
        total_area_mm2 += area;
        tris.push(EvalTri {
            p: [p0, p1, p2],
            normal,
            area,
        });
    }

    let face_normals: HashMap<&str, Vec3> = mesh
        .faces
        .iter()
        .map(|f| (f.path.as_str(), f.normal.normalize()))
        .collect();

    // `dot(n, -up) > cos(42°) ≈ 0.74314` corresponds to > 48° overhang from vertical.
    let cos_42 = 42.0_f32.to_radians().cos();
    let has_fea = !stress_zones.is_empty();

    let mut raw: Vec<RawMetrics> = Vec::with_capacity(6);
    for orient in BuildOrientation::ALL {
        let up = orient.up_axis();
        let down = up.scale(-1.0);

        let mut h_min = f32::INFINITY;
        let mut h_max = f32::NEG_INFINITY;
        for t in &tris {
            for pt in t.p {
                let h = pt.dot(up);
                h_min = h_min.min(h);
                h_max = h_max.max(h);
            }
        }
        if !h_min.is_finite() || !h_max.is_finite() {
            h_min = 0.0;
            h_max = 1.0;
        }
        let height_mm = (h_max - h_min).max(0.1);

        let mut bed_contact_area_mm2 = 0.0_f32;
        let mut overhang_area_mm2 = 0.0_f32;
        let bed_tol = 0.35_f32;

        for t in &tris {
            let nd = t.normal.dot(down);
            let t_h_mid = (t.p[0].dot(up) + t.p[1].dot(up) + t.p[2].dot(up)) / 3.0;
            let t_h_min = t.p[0].dot(up).min(t.p[1].dot(up)).min(t.p[2].dot(up));
            if nd > 0.96 && t_h_mid <= h_min + bed_tol {
                bed_contact_area_mm2 += t.area;
            } else if nd > cos_42 && t_h_min > h_min + bed_tol {
                overhang_area_mm2 += t.area;
            }
        }

        let z_strength_score =
            compute_z_strength_score(orient, stress_zones, &face_normals, &tris, height_mm);

        raw.push(RawMetrics {
            orientation: orient,
            z_strength_score,
            overhang_area_mm2,
            bed_contact_area_mm2,
            height_mm,
            total_area_mm2: total_area_mm2.max(1.0),
        });
    }

    let max_overhang = raw
        .iter()
        .map(|r| r.overhang_area_mm2)
        .fold(0.0_f32, f32::max)
        .max(10.0);
    let max_bed = raw
        .iter()
        .map(|r| r.bed_contact_area_mm2)
        .fold(0.0_f32, f32::max)
        .max(10.0);
    let min_h = raw
        .iter()
        .map(|r| r.height_mm)
        .fold(f32::INFINITY, f32::min)
        .max(0.1);
    let max_h = raw
        .iter()
        .map(|r| r.height_mm)
        .fold(0.0_f32, f32::max)
        .max(min_h + 0.1);

    // Reference metrics for Upright (+Z) to build clear comparative rationales
    let upright_raw = &raw[0];
    let upright_strength = upright_raw.z_strength_score;
    let upright_overhang = upright_raw.overhang_area_mm2;

    let mut candidates: Vec<OrientationCandidate> = raw
        .iter()
        .map(|r| {
            // Normalize overhang relative to both worst candidate and total surface area
            let ov_scale = max_overhang.max(r.total_area_mm2 * 0.15);
            let overhang_term = (1.0 - r.overhang_area_mm2 / ov_scale).clamp(0.0, 1.0);
            let bed_term = (r.bed_contact_area_mm2 / max_bed).clamp(0.0, 1.0);
            let height_term =
                (1.0 - ((r.height_mm - min_h) / (max_h - min_h).max(1.0))).clamp(0.0, 1.0);

            let instability_penalty = if r.bed_contact_area_mm2 < 2.0 {
                0.14
            } else if r.bed_contact_area_mm2 < max_bed * 0.08 {
                0.05
            } else {
                0.0
            };

            let mut composite = if has_fea {
                0.52 * r.z_strength_score
                    + 0.23 * overhang_term
                    + 0.15 * bed_term
                    + 0.10 * height_term
                    - instability_penalty
            } else {
                0.15 * r.z_strength_score
                    + 0.45 * overhang_term
                    + 0.25 * bed_term
                    + 0.15 * height_term
                    - instability_penalty
            };
            composite = composite.clamp(0.0, 1.0);

            let rationale = build_candidate_rationale(
                r,
                upright_strength,
                upright_overhang,
                has_fea,
            );

            OrientationCandidate {
                orientation: r.orientation,
                z_strength_score: r.z_strength_score,
                overhang_area_mm2: r.overhang_area_mm2,
                bed_contact_area_mm2: r.bed_contact_area_mm2,
                height_mm: r.height_mm,
                composite_score: composite,
                rationale,
            }
        })
        .collect();

    let current = candidates[0].clone();

    candidates.sort_by(|a, b| {
        b.composite_score
            .total_cmp(&a.composite_score)
            .then_with(|| b.z_strength_score.total_cmp(&a.z_strength_score))
            .then_with(|| a.overhang_area_mm2.total_cmp(&b.overhang_area_mm2))
            .then_with(|| b.bed_contact_area_mm2.total_cmp(&a.bed_contact_area_mm2))
    });

    let best = candidates[0].clone();
    let should_reorient = best.orientation != BuildOrientation::UprightPosZ
        && (best.composite_score - current.composite_score) > 0.035;

    let recommended = if should_reorient {
        best
    } else {
        current.clone()
    };

    let summary = if should_reorient {
        recommended.rationale.clone()
    } else {
        format!(
            "Keep Upright (+Z): already near-optimal (Z-strength {:.0}%, overhang {:.0} mm², bed contact {:.0} mm²)",
            current.z_strength_score * 100.0,
            current.overhang_area_mm2,
            current.bed_contact_area_mm2
        )
    };

    OrientationRecommendation {
        current,
        recommended,
        candidates,
        should_reorient,
        summary,
    }
}

/// Compute orthotropic FDM interlayer strength score (`0.35..1.0`, higher is stronger).
///
/// FDM parts have ~45–55% lower tensile strength across Z layer lines than within XY filament
/// planes. When FEA `stress_zones` are supplied, high-stress hotspots with high `z_tension_ratio`
/// are heavily penalized if the candidate `up` axis stays aligned with model ±Z and rewarded when
/// rotated onto a side orientation so the principal tension runs along continuous XY filament paths.
fn compute_z_strength_score(
    orient: BuildOrientation,
    stress_zones: &[StressZone],
    face_normals: &HashMap<&str, Vec3>,
    tris: &[EvalTri],
    height_mm: f32,
) -> f32 {
    let up = orient.up_axis();

    if stress_zones.is_empty() {
        // Geometry-only fallback: lower height / wider footprint implies less vertical Z cantilevering
        let mut max_span = height_mm;
        for ax in [Vec3::X, Vec3::Y, Vec3::Z] {
            let mut lo = f32::INFINITY;
            let mut hi = f32::NEG_INFINITY;
            for t in tris {
                for pt in t.p {
                    let v = pt.dot(ax);
                    lo = lo.min(v);
                    hi = hi.max(v);
                }
            }
            if lo.is_finite() && hi.is_finite() {
                max_span = max_span.max(hi - lo);
            }
        }
        let aspect = (height_mm / max_span.max(0.1)).clamp(0.0, 1.0);
        return (0.95 - 0.25 * aspect).clamp(0.55, 0.95);
    }

    let mut weighted_strength = 0.0_f32;
    let mut total_weight = 0.0_f32;

    for zone in stress_zones {
        let r_z = zone.z_tension_ratio.clamp(0.0, 1.0);
        let r_xy = (1.0 - r_z).clamp(0.0, 1.0);

        // Estimate fraction of this zone's tensile load aligned with the candidate build `up` axis.
        let align_with_up = if up.z.abs() > 0.9 {
            // Upright (+Z) or Flipped (-Z): model Z tension stays directly aligned with interlayer Z!
            r_z
        } else {
            // Side orientation (±X or ±Y): original model Z tension now runs cleanly in strong XY!
            // Remaining in-plane stress splits across the two horizontal axes; bias gently by face normal.
            let face_bias = zone
                .face_path
                .as_deref()
                .and_then(|fp| face_normals.get(fp))
                .map(|n| n.dot(up).abs())
                .unwrap_or(0.5);
            (r_xy * (0.35 + 0.30 * face_bias)).clamp(0.0, 1.0)
        };

        // Orthotropic FDM interlayer knockdown (~55% strength loss under pure Z tension)
        let zone_strength = (1.0 - 0.55 * align_with_up).clamp(0.35, 1.0);
        // Weight peak stress hotspots super-linearly so the failure-governing zone dominates
        let weight = zone.stress_mpa.max(0.5).powf(1.5);
        weighted_strength += weight * zone_strength;
        total_weight += weight;
    }

    if total_weight > 1e-6 {
        (weighted_strength / total_weight).clamp(0.35, 1.0)
    } else {
        0.85
    }
}

fn build_candidate_rationale(
    r: &RawMetrics,
    upright_strength: f32,
    upright_overhang: f32,
    has_fea: bool,
) -> String {
    let phrase = r.orientation.rotation_phrase();
    if r.orientation == BuildOrientation::UprightPosZ {
        return format!(
            "{phrase}: Z-strength {:.0}%, overhang {:.0} mm², bed contact {:.0} mm²",
            r.z_strength_score * 100.0,
            r.overhang_area_mm2,
            r.bed_contact_area_mm2
        );
    }

    let mut reasons = Vec::new();
    if has_fea {
        let gain_pct = ((r.z_strength_score / upright_strength.max(0.1)) - 1.0) * 100.0;
        if gain_pct > 5.0 {
            reasons.push(format!(
                "aligns peak tensile zone with XY layers (+{gain_pct:.0}% interlayer strength)"
            ));
        } else if gain_pct < -5.0 {
            reasons.push(format!(
                "reduces interlayer strength ({gain_pct:.0}%)"
            ));
        } else {
            reasons.push(format!(
                "maintains {:.0}% interlayer strength",
                r.z_strength_score * 100.0
            ));
        }
    }

    if upright_overhang > 5.0 && r.overhang_area_mm2 < upright_overhang * 0.85 {
        reasons.push(format!(
            "cuts overhang area from {:.0} mm² to {:.0} mm²",
            upright_overhang, r.overhang_area_mm2
        ));
    } else if r.overhang_area_mm2 > upright_overhang + 15.0 {
        reasons.push(format!(
            "overhang area {:.0} mm² (bed contact {:.0} mm²)",
            r.overhang_area_mm2, r.bed_contact_area_mm2
        ));
    } else {
        reasons.push(format!(
            "overhang {:.0} mm², bed contact {:.0} mm²",
            r.overhang_area_mm2, r.bed_contact_area_mm2
        ));
    }

    format!("{phrase}: {}", reasons.join(" and "))
}
