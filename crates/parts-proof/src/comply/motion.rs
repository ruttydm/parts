use super::{Audit, Body, Code, ComplianceSpec, Severity};
use parts_geom::Vec3;
use parts_lang::{PartDoc, apply_declarative_joints};
use serde::{Deserialize, Serialize};

/// Time-ordered clearances between opposing surfaces (including local gaps
/// which are not the global minimum, e.g. jaws sharing a pivot).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GapSweep {
    pub moving: String,
    pub fixed: String,
    pub gaps_mm: Vec<f32>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PinchMeasurement {
    pub moving: String,
    pub fixed: String,
    pub min_gap_mm: f32,
    pub max_gap_mm: f32,
    pub closing_in_band: bool,
    pub samples: usize,
}

fn evaluate(a: &mut Audit<'_>, s: &GapSweep, out: &mut Vec<PinchMeasurement>) {
    let Some(m) = a.part(&s.moving) else {
        return;
    };
    let Some(f) = a.part(&s.fixed) else {
        return;
    };
    if m.part_id == f.part_id
        || s.gaps_mm.len() < 2
        || s.gaps_mm.iter().any(|g| !g.is_finite() || *g < 0.)
    {
        a.unknown(
            Code::Ref,
            &s.moving,
            "Need two distinct parts and at least two valid gap samples",
        );
        return;
    }
    let min = s.gaps_mm.iter().copied().fold(f32::INFINITY, f32::min);
    let max = s.gaps_mm.iter().copied().fold(0., f32::max);
    // Include a single step crossing the whole danger interval.
    let danger = s
        .gaps_mm
        .windows(2)
        .any(|g| g[0] > g[1] + 1e-5 && g[0] >= 4. && g[1] <= 25.);
    if danger {
        a.mark(m.part_id, None, 1.);
        a.mark(f.part_id, None, 1.);
    }
    out.push(PinchMeasurement {
        moving: s.moving.clone(),
        fixed: s.fixed.clone(),
        min_gap_mm: min,
        max_gap_mm: max,
        closing_in_band: danger,
        samples: s.gaps_mm.len(),
    });
    a.check(
        Code::Pinch,
        if danger {
            Severity::Fail
        } else {
            Severity::Pass
        },
        &s.moving,
        "Pinch and shear",
        format!("{} to {}: {min:.3}–{max:.3} mm", s.moving, s.fixed),
        "No closing travel intersecting [4, 25] mm",
        if danger {
            "Guard the closing gap or limit travel."
        } else {
            "No closing interval in the sampled gap history."
        },
    );
}

pub(super) fn run(
    a: &mut Audit<'_>,
    doc: &PartDoc,
    s: &ComplianceSpec,
    out: &mut Vec<PinchMeasurement>,
) {
    for gap in &s.gaps {
        evaluate(a, gap, out);
    }
    for j in &doc.joints {
        let kind = j.kind.to_ascii_lowercase();
        if kind == "fixed" {
            continue;
        }
        let Some(m) = a.part(&j.child) else {
            continue;
        };
        let Some(f) = a.part(&j.parent) else {
            continue;
        };
        let range = j.range_max - j.range_min;
        if !matches!(kind.as_str(), "prismatic" | "revolute" | "helical")
            || !range.is_finite()
            || range <= 0.
            || !j.axis.into_iter().chain(j.origin_mm).all(f32::is_finite)
            || Vec3::from_array(j.axis).len_sq() < 1e-8
        {
            a.unknown(Code::Ref, &j.name, "Invalid joint range, kind or axis");
            continue;
        }
        let mut sweep = GapSweep {
            moving: m.name.clone(),
            fixed: f.name.clone(),
            gaps_mm: vec![],
        };
        let fixed = &a.bodies[&f.part_id];
        // Use the DSL's degrees/mm and helical pitch. One joint moves at a time,
        // from the supplied zero pose with the other joints locked.
        let steps = (range.ceil() as usize).clamp(2, 360);
        for i in 0..=steps {
            let val = j.range_min + range * (i as f32 / steps as f32);
            let mut pose = a.mesh.clone();
            apply_declarative_joints(&mut pose, std::slice::from_ref(j), val);
            let Some(moving) = Body::new(&pose, m.part_id) else {
                a.unknown(Code::Solid, &j.child, "Invalid transformed geometry");
                break;
            };
            let upper = moving_distance_bound(a, f.part_id, &pose, m.part_id);
            sweep.gaps_mm.push(fixed.gap(&moving, upper));
        }
        if sweep.gaps_mm.len() == steps + 1 {
            evaluate(a, &sweep, out);
        }
    }
}

fn moving_distance_bound(
    a: &Audit<'_>,
    fixed: u32,
    pose: &parts_geom::SceneMesh,
    moving: u32,
) -> f32 {
    let first = |mesh: &parts_geom::SceneMesh, id| {
        Vec3::from_array(mesh.vertices.iter().find(|v| v.part_id == id).unwrap().pos)
    };
    first(a.mesh, fixed).sub(first(pose, moving)).len() + 0.001
}
