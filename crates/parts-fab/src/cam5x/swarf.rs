//! Simultaneous RTCP paths in the part frame. Each component is a separate
//! setup. Feed, work offset, pivot calibration and travel limits need review.
use super::{HolderCollision, SpindleHolderEnvelope, collision::Checker};
use parts_geom::{PartKind, SceneMesh, Vec3};
use serde::Serialize;
use std::fmt::Write;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum FiveAxisStrategy {
    Swarf,
    Flowline,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum RotaryLayout {
    AcTrunnion,
    BcHeadTable,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum TcpPost {
    Fanuc,
    Haas,
    Heidenhain,
    Siemens,
    LinuxCnc,
}
#[derive(Clone, Debug)]
pub struct Cam5xOptions {
    pub part_id: Option<u32>,
    pub strategy: FiveAxisStrategy,
    pub layout: RotaryLayout,
    pub post: TcpPost,
    pub lead_deg: f32,
    pub tilt_deg: f32,
    pub stepover_mm: f32,
    pub radius_mm: f32,
    pub feed_mm_min: f32,
    pub holder: SpindleHolderEnvelope,
    pub auto_tilt: bool,
}
impl Default for Cam5xOptions {
    fn default() -> Self {
        Self {
            part_id: None,
            strategy: FiveAxisStrategy::Flowline,
            layout: RotaryLayout::AcTrunnion,
            post: TcpPost::Fanuc,
            lead_deg: 10.,
            tilt_deg: 5.,
            stepover_mm: 1.,
            radius_mm: 3.,
            feed_mm_min: 600.,
            holder: Default::default(),
            auto_tilt: true,
        }
    }
}
#[derive(Clone, Copy, Debug, Serialize)]
pub struct FiveAxisPoint {
    pub part_id: u32,
    pub tip: Vec3,
    pub axis: Vec3,
    /// Signed A (AC) or B (BC), followed by unwrapped C.
    pub rotary_deg: [f32; 2],
    pub contact: Option<Vec3>,
    pub normal: Vec3,
    pub adjusted: bool,
}
#[derive(Clone, Debug, Serialize)]
pub struct Cam5xToolpath {
    pub layout: RotaryLayout,
    pub strategy: FiveAxisStrategy,
    pub points: Vec<FiveAxisPoint>,
    pub collisions: Vec<HolderCollision>,
    pub gcode: String,
}

impl RotaryLayout {
    /// Work-frame spindle direction: Rz(-C) Rx(-A) Z or Rz(-C) Ry(B) Z.
    pub fn axis(self, [t, c]: [f32; 2]) -> Vec3 {
        let (s, k) = t.to_radians().sin_cos();
        let (u, v) = c.to_radians().sin_cos();
        match self {
            Self::AcTrunnion => Vec3::new(s * u, s * v, k),
            Self::BcHeadTable => Vec3::new(s * v, -s * u, k),
        }
    }
    pub fn inverse(self, n: Vec3, prev: [f32; 2]) -> [f32; 2] {
        let r = n.x.hypot(n.y);
        let tilt = r.atan2(n.z).to_degrees();
        if r < 1e-6 {
            return [tilt, prev[1]];
        }
        let c = match self {
            Self::AcTrunnion => n.x.atan2(n.y),
            Self::BcHeadTable => (-n.y).atan2(n.x),
        }
        .to_degrees();
        let unwrap = |a: f32| a + 360. * ((prev[1] - a) / 360.).round();
        let a = [tilt, unwrap(c)];
        let b = [-tilt, unwrap(c + 180.)];
        if step(prev, a) <= step(prev, b) { a } else { b }
    }
}
fn step(a: [f32; 2], b: [f32; 2]) -> f32 {
    (a[0] - b[0]).abs().max((a[1] - b[1]).abs())
}

struct Setup<'a> {
    id: u32,
    check: Checker,
    opt: &'a Cam5xOptions,
    safe: f32,
    points: Vec<FiveAxisPoint>,
}
impl Setup<'_> {
    fn raise(&mut self) {
        if let Some(&p) = self.points.last()
            && p.contact.is_some()
        {
            self.points.push(FiveAxisPoint {
                contact: None,
                tip: Vec3::new(p.tip.x, p.tip.y, self.safe),
                ..p
            })
        }
    }
    fn cut(&mut self, contact: Vec3, n: Vec3, axis: Vec3, mut link: bool) {
        let o = self.opt;
        let ball = o.strategy == FiveAxisStrategy::Flowline;
        let center = contact.add(n.scale(o.radius_mm));
        let tip = |a: Vec3| {
            if ball {
                center.sub(a.scale(o.radius_mm))
            } else {
                center
            }
        };
        let mut dir = axis;
        if o.auto_tilt && self.check.hit(tip(axis), axis, &o.holder).is_some() {
            let side = axis.cross(n).normalize();
            'search: for degrees in [5f32, 10., 15., 20.] {
                for v in [side, side.scale(-1.), Vec3::Z, n] {
                    if !ball && v != side && v != side.scale(-1.) {
                        continue;
                    }
                    let candidate = axis.add(v.scale(degrees.to_radians().tan())).normalize();
                    if candidate.z > 0.
                        && (!ball || candidate.dot(n).abs() < 0.99999)
                        && self
                            .check
                            .hit(tip(candidate), candidate, &o.holder)
                            .is_none()
                    {
                        dir = candidate;
                        break 'search;
                    }
                }
            }
        }
        let last = self.points.last().map_or([0., 0.], |p| p.rotary_deg);
        let rot = o.layout.inverse(dir, last);
        let cut = FiveAxisPoint {
            part_id: self.id,
            tip: tip(dir),
            axis: dir,
            rotary_deg: rot,
            normal: n,
            contact: Some(contact),
            adjusted: dir != axis,
        };
        let count = (step(rot, last) / 12.).ceil().max(1.) as usize;
        link |= count > 1 || self.points.is_empty();
        if link {
            self.raise();
            let dest = Vec3::new(cut.tip.x, cut.tip.y, self.safe);
            let from = self.points.last().map_or(dest, |p| p.tip);
            for i in 1..=count {
                let f = i as f32 / count as f32;
                let r = [
                    last[0] + (rot[0] - last[0]) * f,
                    last[1] + (rot[1] - last[1]) * f,
                ];
                self.points.push(FiveAxisPoint {
                    tip: from.add(dest.sub(from).scale(f)),
                    axis: o.layout.axis(r),
                    rotary_deg: r,
                    contact: None,
                    ..cut
                })
            }
        }
        self.points.push(cut);
    }
    fn flowline(&mut self) {
        let b = self.check.tree.bounds();
        let pitch = self.opt.stepover_mm;
        let nx = (b.size().x / pitch).ceil() as usize;
        let ny = (b.size().y / pitch).ceil() as usize;
        for row in 0..ny {
            let mut previous: Option<Vec3> = None;
            let y = b.min.y + (row as f32 + 0.5) * b.size().y / ny as f32;
            for col in 0..nx {
                let x = b.min.x + (col as f32 + 0.5) * b.size().x / nx as f32;
                let Some(hit) = self.check.tree.ray_cast(
                    Vec3::new(x, y, self.safe),
                    Vec3::Z.scale(-1.),
                    0.,
                    f32::INFINITY,
                ) else {
                    previous = None;
                    continue;
                };
                let n = hit.normal;
                if n.z <= 0.05 {
                    previous = None;
                    continue;
                }
                let along = Vec3::Y.cross(n).normalize();
                let across = n.cross(along);
                let (s, c) = self.opt.lead_deg.to_radians().sin_cos();
                let (u, v) = self.opt.tilt_deg.to_radians().sin_cos();
                let axis = n
                    .scale(c * v)
                    .add(along.scale(s * v))
                    .add(across.scale(u))
                    .normalize();
                if axis.z <= 0. {
                    previous = None;
                    continue;
                }
                let link = previous.is_none_or(|p| p.sub(hit.point).len() > pitch * 1.6);
                self.cut(hit.point, n, axis, link);
                previous = Some(hit.point);
            }
        }
    }
    fn swarf(&mut self, m: &SceneMesh) {
        // Cancel opposing edges within the wall band. This leaves trimmed
        // rails, including inclined rails, without internal facet diagonals.
        let key = |p: Vec3| p.to_array().map(|x| (x * 10000.).round() as i64);
        let mut rails = std::collections::BTreeMap::new();
        for t in m.indices.as_chunks::<3>().0 {
            if m.vertices[t[0] as usize].part_id != self.id {
                continue;
            }
            let p = t.map(|i| Vec3::from_array(m.vertices[i as usize].pos));
            let cross = p[1].sub(p[0]).cross(p[2].sub(p[0]));
            if cross.len() < 1e-6 {
                continue;
            }
            let n = cross.normalize();
            if n.z.abs() > 0.5 {
                continue;
            }
            for i in 0..3 {
                let (a, b) = (p[i], p[(i + 1) % 3]);
                if rails.remove(&(key(b), key(a))).is_none() {
                    rails.insert((key(a), key(b)), (a, b, n));
                }
            }
        }
        for (a, b, n) in rails.into_values() {
            // The inward co-normal points up at a lower boundary.
            if n.cross(b.sub(a)).z <= 1e-5 {
                continue;
            }
            let axis = Vec3::Z.sub(n.scale(n.z)).normalize();
            let steps = (b.sub(a).len() / self.opt.stepover_mm).ceil().max(1.) as usize;
            for i in 0..=steps {
                let point = a.add(b.sub(a).scale(i as f32 / steps as f32));
                self.cut(point, n, axis, i == 0)
            }
        }
    }
}

pub fn plan_5axis_cam(mesh: &SceneMesh, opt: &Cam5xOptions) -> Result<Cam5xToolpath, String> {
    if !opt.holder.valid()
        || ![opt.stepover_mm, opt.radius_mm, opt.feed_mm_min]
            .iter()
            .all(|v| v.is_finite() && *v > 0.)
        || ![opt.lead_deg, opt.tilt_deg].iter().all(|v| v.abs() < 80.)
        || (opt.strategy == FiveAxisStrategy::Flowline && opt.lead_deg.hypot(opt.tilt_deg) < 0.001)
    {
        return Err("#REF! invalid tool, feed or orientation".into());
    }
    let mut points = vec![];
    let mut collisions = vec![];
    for p in mesh.parts.iter().filter(|p| {
        opt.part_id
            .map_or(matches!(p.kind, PartKind::Printed), |id| p.part_id == id)
    }) {
        let check = Checker::new(mesh, Some(p.part_id));
        let bounds = check.tree.bounds();
        if check.tree.is_empty() {
            return Err("#SOLID! empty component".into());
        }
        let span = bounds.size();
        if span.len() / opt.stepover_mm > 10000. || span.x * span.y / opt.stepover_mm.powi(2) > 2e6
        {
            return Err("#REF! stepover too small".into());
        }
        let mut setup = Setup {
            id: p.part_id,
            check,
            opt,
            safe: bounds.max.z + 10. + opt.radius_mm,
            points: vec![],
        };
        match opt.strategy {
            FiveAxisStrategy::Flowline => setup.flowline(),
            FiveAxisStrategy::Swarf => setup.swarf(mesh),
        }
        setup.raise();
        // Return to neutral between independent setups.
        if let Some(&last) = setup.points.last() {
            let [t, c] = last.rotary_deg;
            let steps = (t.abs().max(c.abs()) / 12.).ceil() as usize;
            for i in 1..=steps {
                let f = 1. - i as f32 / steps as f32;
                let r = [t * f, c * f];
                setup.points.push(FiveAxisPoint {
                    rotary_deg: r,
                    axis: opt.layout.axis(r),
                    ..last
                })
            }
        }
        for pose in setup.points {
            if let Some(stage) = setup.check.hit(pose.tip, pose.axis, &opt.holder) {
                collisions.push(HolderCollision {
                    pose_index: points.len(),
                    stage,
                    diagnostic: format!(
                        "#COLLISION! part {} stage {stage} pose {}",
                        p.name,
                        points.len()
                    ),
                })
            }
            points.push(pose)
        }
    }
    if points.is_empty() {
        return Err("#REF! no accessible toolpath".into());
    }
    let gcode = if collisions.is_empty() {
        post(&points, opt)
    } else {
        String::new()
    };
    Ok(Cam5xToolpath {
        layout: opt.layout,
        strategy: opt.strategy,
        points,
        collisions,
        gcode,
    })
}
fn post(points: &[FiveAxisPoint], opt: &Cam5xOptions) -> String {
    let (on, off) = match opt.post {
        TcpPost::Fanuc => ("G43.4 H01", "G49"),
        TcpPost::Haas => ("G234 H01", "G49"),
        TcpPost::Heidenhain => ("M128", "M129"),
        TcpPost::Siemens => ("TRAORI", "TRAFOOF"),
        TcpPost::LinuxCnc => ("(REQUIRES TCP KINEMATICS)\nG43 H1", "G49"),
    };
    let word = match opt.layout {
        RotaryLayout::AcTrunnion => 'A',
        RotaryLayout::BcHeadTable => 'B',
    };
    let mut out = String::from("G90 G94 G17 G21 G54\nT1 M6\n");
    let mut id = None;
    for p in points {
        if id != Some(p.part_id) {
            if id.is_some() {
                writeln!(out, "M05\n{off}\nM00 (CHANGE SETUP)").unwrap()
            }
            writeln!(
                out,
                "(PART {})\nS10000 M03\n{on}\nG0 Z{:.4}",
                p.part_id, p.tip.z
            )
            .unwrap();
            id = Some(p.part_id)
        }
        let [t, c] = p.rotary_deg;
        writeln!(
            out,
            "G1 X{:.4} Y{:.4} Z{:.4} {word}{t:.4} C{c:.4} F{:.2}",
            p.tip.x, p.tip.y, p.tip.z, opt.feed_mm_min
        )
        .unwrap();
    }
    writeln!(out, "M05\n{off}\nM30").unwrap();
    out
}
