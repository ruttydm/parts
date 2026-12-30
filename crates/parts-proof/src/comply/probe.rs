use super::{Audit, Code, ComplianceSpec, Severity};
use parts_geom::Vec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Aperture {
    /// Centre of the outer guard plane. Width and height describe the clear slot.
    pub center_mm: Vec3,
    pub inward: Vec3,
    pub width_axis: Vec3,
    pub width_mm: f32,
    pub height_mm: f32,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum HazardKind {
    LivePad { volts: f32 },
    SpinningBlade,
    BareBusbar,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Hazard {
    pub part: String,
    /// Exposed witness point in world coordinates, e.g. on a blade sweep.
    pub point_mm: Vec3,
    pub kind: HazardKind,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProbeMeasurement {
    pub part: String,
    pub aperture_index: usize,
    pub opening_mm: f32,
    /// Straight-line distance from the closest admissible entry to the witness.
    pub reach_mm: f32,
    pub reachable: bool,
    pub bends_deg: Option<[f32; 2]>,
    pub insertion_mm: Option<f32>,
}

const R: f32 = 6.;
const LENGTH: f32 = 80.;

fn finite(v: Vec3) -> bool {
    v.to_array().into_iter().all(f32::is_finite)
}

impl Aperture {
    fn frame(&self) -> Option<(Vec3, Vec3, Vec3)> {
        let n = self.inward.normalize();
        let y = n.cross(self.width_axis);
        (finite(self.center_mm)
            && finite(self.inward)
            && finite(self.width_axis)
            && self.inward.len() > 1e-6
            && y.len() > 1e-6
            && [self.width_mm, self.height_mm]
                .iter()
                .all(|d| d.is_finite() && *d > 0.))
        .then(|| (n, y.cross(n).normalize(), y.normalize()))
    }
}

/// Search the coplanar two-knuckle envelope. For each pose, solve continuous
/// insertion along the slot normal for the fingertip sphere closest to the target.
/// The three swept capsules have centreline lengths 30, 30 and 14 mm. The rounded
/// end supplies the final 6 mm. Reject poses intersecting guard or baffle triangles.
fn sweep(a: &Audit<'_>, id: u32, entry: Vec3, n: Vec3, point: Vec3) -> Option<([f32; 2], f32)> {
    let v = point.sub(entry);
    let depth = v.dot(n);
    if depth < 0. || v.len() > LENGTH + 1e-5 {
        return None;
    }
    let sideways = v.sub(n.scale(depth));
    let side = sideways.normalize();
    let dir = |angle: f32| {
        let (s, c) = angle.to_radians().sin_cos();
        n.scale(c).add(side.scale(s))
    };
    for first in (0..=90).step_by(5) {
        for second in (0..=90).step_by(5) {
            if sideways.len() < 1e-5 && (first != 0 || second != 0) {
                continue;
            }
            let mid = dir(first as f32).scale(30.);
            let end = dir((first + second) as f32).scale(14.);
            let tip = n.scale(30.).add(mid).add(end);
            let back = (tip.dot(n) - depth).clamp(0., LENGTH);
            let base = entry.sub(n.scale(back));
            if base.add(tip).sub(point).len() > R + 1e-5 {
                continue;
            }
            let j1 = base.add(n.scale(30.));
            let j2 = j1.add(mid);
            // Do not bend around the outside of an aperture.
            if first != 0 && back > 30. || second != 0 && j2.sub(entry).dot(n) < 0. {
                continue;
            }
            let points = [base, j1, j2, j2.add(end)];
            if !a.bodies.iter().any(|(&part, body)| {
                part != id && points.windows(2).any(|p| body.blocks(p[0], p[1], R))
            }) {
                return Some(([first as f32, second as f32], LENGTH - back));
            }
        }
    }
    None
}

pub(super) fn run(a: &mut Audit<'_>, s: &ComplianceSpec, out: &mut Vec<ProbeMeasurement>) {
    for h in &s.hazards {
        if let HazardKind::LivePad { volts } = h.kind {
            if !volts.is_finite() {
                a.unknown(Code::Unit, &h.part, "Invalid voltage");
                continue;
            }
            if volts.abs() <= 60. {
                continue;
            }
        }
        let Some(p) = a.part(&h.part) else {
            continue;
        };
        if !finite(h.point_mm) || s.apertures.is_empty() {
            a.unknown(
                Code::Ref,
                &h.part,
                "Supply a finite witness and at least one entry aperture",
            );
            continue;
        }
        for (i, ap) in s.apertures.iter().enumerate() {
            let Some((n, x, y)) = ap.frame() else {
                a.unknown(Code::Ref, &h.part, "Invalid aperture frame or dimensions");
                continue;
            };
            let opening_mm = ap.width_mm.min(ap.height_mm);
            let v = h.point_mm.sub(ap.center_mm);
            let dx = (ap.width_mm / 2. - R).max(0.);
            let dy = (ap.height_mm / 2. - R).max(0.);
            let entry = |u: f32, w: f32| ap.center_mm.add(x.scale(u)).add(y.scale(w));
            let u = v.dot(x).clamp(-dx, dx);
            let w = v.dot(y).clamp(-dy, dy);
            let reach_mm = h.point_mm.sub(entry(u, w)).len();
            let mut pose = None;
            if opening_mm >= 2. * R && reach_mm <= LENGTH {
                'search: for ax in [u, 0., -dx, dx] {
                    for ay in [w, 0., -dy, dy] {
                        pose = sweep(a, p.part_id, entry(ax, ay), n, h.point_mm);
                        if pose.is_some() {
                            break 'search;
                        }
                    }
                }
            }
            let reachable = pose.is_some();
            out.push(ProbeMeasurement {
                part: h.part.clone(),
                aperture_index: i,
                opening_mm,
                reach_mm,
                reachable,
                bends_deg: pose.map(|p| p.0),
                insertion_mm: pose.map(|p| p.1),
            });
            if reachable {
                a.mark(p.part_id, None, 1.);
            }
            let detail = if reachable {
                "Hazard accessible. Narrow the vent, recess the target or add an insulating baffle."
            } else {
                "No accessible pose in the sampled entry and 5° joint sweep."
            };
            a.check(
                Code::FingerProbe,
                if reachable {
                    Severity::Fail
                } else {
                    Severity::Pass
                },
                &h.part,
                "Probe B accessibility",
                format!("slot {i}: minimum {opening_mm:.2} mm, reach {reach_mm:.2} mm"),
                "Ø12 × 80 mm, two 0–90° joints",
                detail,
            );
        }
    }
}
