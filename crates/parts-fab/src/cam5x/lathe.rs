//! Single-spindle metric turning, diameter programming. Z0 is the front
//! (largest model Z), with stock extending towards negative Z. Boring assumes
//! a drilled pilot; threading assumes space for spindle sync and runout.
use crate::CncPostProcessor;
use parts_geom::{SceneMesh, ThreadSpec, Vec3};
use serde::Serialize;
use std::{collections::BTreeMap, fmt::Write};

#[derive(Clone, Copy, Debug)]
pub struct CrossDrill {
    pub z_mm: f32,
    pub c_deg: f32,
    pub depth_mm: f32,
}
#[derive(Clone, Debug)]
pub struct LatheOptions {
    pub post: CncPostProcessor,
    pub css_m_min: u32,
    pub max_rpm: u32,
    pub spring_passes: u8,
    pub part_off: bool,
    /// Requires Haas-compatible M154/M155 C-axis and M133/M135 live tooling.
    pub cross_drills: Vec<CrossDrill>,
    /// Front-end thread callouts for cosmetic (unmodeled) threads.
    pub threads: Vec<ThreadSpec>,
}
impl Default for LatheOptions {
    fn default() -> Self {
        Self {
            post: CncPostProcessor::Fanuc,
            css_m_min: 150,
            max_rpm: 3500,
            spring_passes: 2,
            part_off: false,
            cross_drills: vec![],
            threads: vec![],
        }
    }
}
#[derive(Clone, Copy, Debug, Serialize)]
pub struct MetricThread {
    pub external: bool,
    pub major_mm: f32,
    pub pitch_mm: f32,
    pub length_mm: f32,
    pub minor_mm: f32,
    pub pitch_diameter_mm: f32,
    pub depth_mm: f32,
}
impl MetricThread {
    pub fn new(
        major_mm: f32,
        pitch_mm: f32,
        length_mm: f32,
        external: bool,
    ) -> Result<Self, String> {
        if !(6.0..=40.).contains(&major_mm)
            || !(0.2..=4.5).contains(&pitch_mm)
            || !length_mm.is_finite()
            || length_mm < pitch_mm
        {
            return Err("#REF! expected M6..M40 with valid pitch and length".into());
        }
        let h = 3f32.sqrt() * 0.5 * pitch_mm;
        // ISO metric 60° basic pitch diameter, external design root d3,
        // and internal basic minor diameter D1. No tolerance allowance.
        let depth_mm = if external { 17. * h / 24. } else { 5. * h / 8. };
        Ok(Self {
            external,
            major_mm,
            pitch_mm,
            length_mm,
            minor_mm: major_mm - 2. * depth_mm,
            pitch_diameter_mm: major_mm - 0.75 * h,
            depth_mm,
        })
    }
}
#[derive(Clone, Copy, Debug, Serialize)]
pub enum LatheFeature {
    Step {
        z_mm: f32,
        diameter_mm: f32,
    },
    Chamfer {
        start_z: f32,
        end_z: f32,
    },
    Groove {
        start_z: f32,
        end_z: f32,
        diameter_mm: f32,
    },
    Bore {
        diameter_mm: f32,
        end_z: f32,
    },
    Thread(MetricThread),
}
#[derive(Clone, Debug, Serialize)]
pub struct LatheProgram {
    /// Front to back (Z, radius), including both sides of each shoulder.
    pub outer_rz: Vec<[f32; 2]>,
    pub inner_rz: Vec<[f32; 2]>,
    pub features: Vec<LatheFeature>,
    pub gcode: String,
    pub cycle_time_s: f32,
}

type Profile = Vec<[f32; 2]>;
fn extract(m: &SceneMesh) -> Result<(Profile, Profile, Option<MetricThread>), String> {
    if m.parts.len() != 1 || !m.watertight || m.indices.is_empty() {
        return Err("#SOLID! expected one closed turning blank".into());
    }
    let b = m.bounds;
    // An odd tessellation count offsets the bounding-box midpoint. Recover
    // the common center from three well separated OD support points.
    let support = |dir: Vec3| {
        m.vertices
            .iter()
            .map(|v| Vec3::from_array(v.pos))
            .max_by(|a, b| a.dot(dir).total_cmp(&b.dot(dir)))
            .unwrap()
    };
    let a = support(Vec3::X);
    let u = support(Vec3::Y).sub(a);
    let v = support(Vec3::X.scale(-1.)).sub(a);
    let det = 2. * (u.x * v.y - u.y * v.x);
    if det.abs() < 1e-6 {
        return Err("#REF! no cylindrical OD".into());
    }
    let uu = u.x * u.x + u.y * u.y;
    let vv = v.x * v.x + v.y * v.y;
    let center = a.add(Vec3::new(
        (uu * v.y - vv * u.y) / det,
        (vv * u.x - uu * v.x) / det,
        0.,
    ));
    let local = |v: Vec3| v.sub(Vec3::new(center.x, center.y, b.max.z));
    let radius = |p: Vec3| p.x.hypot(p.y);
    let flank: Vec<_> = m
        .faces
        .iter()
        .filter(|f| f.path.contains("thread_flank"))
        .map(|f| f.face_id)
        .collect();
    if !flank.is_empty() {
        // Tagged helical solids use 5H/8 crest-to-root height. Infer the
        // full-depth flank range, excluding the lead-in chamfer and sleeve OD.
        let mut lo = f32::INFINITY;
        let mut hi = 0f32;
        let mut od = 0f32;
        for v in &m.vertices {
            let r = radius(local(Vec3::from_array(v.pos)));
            od = od.max(r);
            if flank.contains(&v.face_id) {
                lo = lo.min(r);
                hi = hi.max(r)
            }
        }
        let external = od - hi < 0.01;
        let major = (2. * hi * 100.).round() / 100.;
        let pitch = ((hi - lo) * 16. / (5. * 3f32.sqrt()) * 1000.).round() / 1000.;
        let thread = MetricThread::new(major, pitch, b.size().z, external)?;
        let cylinder = |r| vec![[0., r], [-b.size().z, r]];
        return Ok((
            cylinder(od),
            if external {
                vec![]
            } else {
                cylinder(thread.minor_mm / 2.)
            },
            Some(thread),
        ));
    }
    // Each ruled band has one triangle per angular sector with a horizontal
    // rim edge. Group by axial interval and orientation, checking coaxiality.
    let mut bands = BTreeMap::<(bool, i64, i64), ([f32; 4], usize)>::new();
    for t in m.indices.as_chunks::<3>().0 {
        let mut p = t.map(|i| local(Vec3::from_array(m.vertices[i as usize].pos)));
        let n = p[1].sub(p[0]).cross(p[2].sub(p[0]));
        if n.len() < 1e-7 {
            continue;
        }
        p.sort_by(|a, b| b.z.total_cmp(&a.z));
        if p[0].z - p[2].z < 1e-5 {
            continue;
        }
        let radial = Vec3::new(p[0].x + p[1].x + p[2].x, p[0].y + p[1].y + p[2].y, 0.);
        let is_id = n.dot(radial) < 0.;
        let band = [p[0].z, radius(p[0]), p[2].z, radius(p[2])];
        let key = (
            is_id,
            (band[0] * 10000.).round() as i64,
            (band[2] * 10000.).round() as i64,
        );
        let (prior, count) = bands.entry(key).or_insert((band, 0));
        for q in p {
            let r = if (q.z - prior[0]).abs() < 1e-4 {
                prior[1]
            } else if (q.z - prior[2]).abs() < 1e-4 {
                prior[3]
            } else {
                return Err("#REF! unsupported non-ruled profile".into());
            };
            if (radius(q) - r).abs() > 0.01 {
                return Err("#REF! part is not axisymmetric about Z".into());
            }
        }
        *count += 1;
    }
    let mut outer = vec![];
    let mut inner = vec![];
    for ((inside, _, _), ([z, r, end, re], count)) in bands.into_iter().rev() {
        if count < 12 {
            return Err("#REF! insufficient rotational symmetry".into());
        }
        let line: &mut Profile = if inside { &mut inner } else { &mut outer };
        if line.last().is_some_and(|p| (p[0] - z).abs() > 0.001) {
            return Err("#REF! overlapping or disjoint turning bands".into());
        }
        if line.last().is_none_or(|p| (p[1] - r).abs() > 0.0001) {
            line.push([z, r]);
        }
        line.push([end, re])
    }
    if outer.is_empty() || inner.first().is_some_and(|p| p[0].abs() > 0.001) {
        return Err("#REF! inaccessible turning profile".into());
    }
    Ok((outer, inner, None))
}

fn tool(n: u8, linux: bool) -> String {
    if linux {
        format!("T{n} M6\nG43 H{n}")
    } else {
        format!("T{n:02}{n:02}")
    }
}
fn groove(code: &mut String, post: CncPostProcessor, safe: f32, start: f32, end: f32, x: f32) {
    writeln!(code, "G0 X{safe:.4}\nG0 Z{start:.4}").unwrap();
    match post {
        CncPostProcessor::Fanuc => {
            writeln!(code, "G75 R0.20\nG75 X{x:.4} Z{end:.4} P1000 Q800 F0.08").unwrap()
        }
        CncPostProcessor::HaasNgc => {
            writeln!(code, "G75 X{x:.4} Z{end:.4} I1. K0.8 F0.08").unwrap()
        }
        _ => {
            // LinuxCNC has no G75. Overlap successive 1 mm blade plunges.
            let count = ((start - end) / 0.8).ceil().max(1.) as usize;
            for i in 0..=count {
                let z = start + (end - start) * i as f32 / count as f32;
                writeln!(code, "G0 Z{z:.4}\nG1 X{x:.4} F0.08\nG0 X{safe:.4}").unwrap();
            }
        }
    }
    writeln!(code, "G0 X{safe:.4}\nG0 Z3.").unwrap()
}
fn thread_cycle(code: &mut String, t: MetricThread, opt: &LatheOptions) {
    let post = opt.post;
    let p = t.pitch_mm;
    let d = t.depth_mm;
    let z = -t.length_mm;
    let (start, target, offset) = if t.external {
        (t.major_mm + 1., t.minor_mm, -1.)
    } else {
        (t.minor_mm - 1., t.major_mm, 1.)
    };
    let first = d.min(0.25);
    let spring = opt.spring_passes;
    writeln!(
        code,
        "{}\nG97 S{} M03\nG0 Z{:.4}\nG0 X{start:.4}",
        tool(
            if t.external { 4 } else { 5 },
            post == CncPostProcessor::LinuxCnc
        ),
        opt.max_rpm.min(600),
        p * 2.
    )
    .unwrap();
    match post {
        CncPostProcessor::Fanuc => writeln!(
            code,
            "G76 P{spring:02}0060 Q050 R0.02\nG76 X{target:.4} Z{z:.4} P{:.0} Q{:.0} F{p:.4}",
            d * 1000.,
            first * 1000.
        )
        .unwrap(),
        CncPostProcessor::HaasNgc => {
            writeln!(
                code,
                "G76 X{target:.4} Z{z:.4} K{d:.4} D{first:.4} A60 F{p:.4}"
            )
            .unwrap();
            for _ in 0..spring {
                writeln!(code, "G92 X{target:.4} Z{z:.4} F{p:.4}").unwrap()
            }
        }
        _ => writeln!(
            code,
            "G76 P{p:.4} Z{z:.4} I{offset:.4} J{:.4} K{:.4} R2 Q29 H{spring}",
            first * 2.,
            d * 2.
        )
        .unwrap(),
    }
    writeln!(code, "G0 X{start:.4}\nG0 Z3.").unwrap()
}

pub fn plan_cnc_lathe(mesh: &SceneMesh, opt: &LatheOptions) -> Result<LatheProgram, String> {
    use CncPostProcessor::*;
    if opt.post == Grbl || opt.max_rpm == 0 || opt.css_m_min == 0 || opt.spring_passes > 99 {
        return Err("#REF! invalid turning post, speed or passes".into());
    }
    let (outer, inner, detected) = extract(mesh)?;
    let linux = opt.post == LinuxCnc;
    let stock = outer.iter().map(|p| 2. * p[1]).fold(0., f32::max) + 2.;
    let safe = stock + 2.;
    let length = mesh.bounds.size().z;
    let mut features = vec![];
    let mut rough = outer.clone();
    for (i, pair) in outer.windows(2).enumerate() {
        let [[z, r], [end, re]] = [pair[0], pair[1]];
        if z == end {
            features.push(LatheFeature::Step {
                z_mm: z,
                diameter_mm: re * 2.,
            })
        } else if (r - re).abs() > 0.0001 {
            features.push(LatheFeature::Chamfer {
                start_z: z,
                end_z: end,
            })
        } else if i > 0
            && i + 2 < outer.len()
            && outer[i - 1][1] > r
            && outer[i + 2][1] > r
            && outer[i - 1][0] == z
            && outer[i + 2][0] == end
        {
            if z - end < 1. {
                return Err("#REF! groove narrower than 1 mm blade".into());
            }
            features.push(LatheFeature::Groove {
                start_z: z,
                end_z: end,
                diameter_mm: r * 2.,
            });
            let bridge = outer[i - 1][1].min(outer[i + 2][1]);
            rough[i][1] = bridge;
            rough[i + 1][1] = bridge;
        }
    }
    rough.dedup();
    let mut code = String::from("G21 G18 G40 G54\n");
    let css = if linux {
        format!("G96 D{} S{} M03", opt.max_rpm, opt.css_m_min)
    } else {
        format!("G50 S{}\nG96 S{} M03", opt.max_rpm, opt.css_m_min)
    };
    if linux {
        code.push_str("G7 G90 G95\no100 sub\n");
        for [z, r] in &rough {
            writeln!(code, "G1 X{:.4} Z{z:.4}", r * 2.).unwrap()
        }
        code.push_str("o100 endsub\n")
    } else {
        code.push_str("G99\n")
    }
    writeln!(
        code,
        "{}\nG0 X{safe:.4} Z3.\n{css}\nG1 Z0 F0.2\nG1 X0 F0.12\nG0 Z3.\nG0 X{safe:.4}",
        tool(1, linux)
    )
    .unwrap();
    if linux {
        code.push_str("F0.20\nG71 Q100 D0.15 I1.5 R0.5\nF0.10\nG70 Q100\n")
    } else {
        if opt.post == Fanuc {
            code.push_str("G71 U1.5 R0.5\nG71 P100 Q200 U0.3 W0.1 F0.20\n")
        } else {
            code.push_str("G71 P100 Q200 D1.5 U0.3 W0.1 F0.20\n")
        }
        writeln!(code, "N100 G0 X{:.4} Z2.", 2. * rough[0][1]).unwrap();
        for (i, [z, r]) in rough.iter().enumerate() {
            let label = if i + 1 == rough.len() { "N200 " } else { "" };
            writeln!(code, "{label}G1 X{:.4} Z{z:.4} F0.10", 2. * r).unwrap()
        }
        code.push_str("G70 P100 Q200\n")
    }
    writeln!(code, "G0 X{safe:.4}\nG0 Z3.").unwrap();
    if !inner.is_empty() {
        let pilot = inner
            .iter()
            .map(|p| 2. * p[1])
            .fold(f32::INFINITY, f32::min)
            - 1.;
        if pilot <= 0. {
            return Err("#REF! bore too small for pilot".into());
        }
        writeln!(
            code,
            "(REQUIRES PILOT DIA {pilot:.4})\n{}\n{css}\nG0 X{pilot:.4}",
            tool(2, linux)
        )
        .unwrap();
        for &[z, r] in &inner {
            writeln!(code, "G1 X{:.4} Z{z:.4} F0.10", 2. * r).unwrap()
        }
        writeln!(code, "G0 X{pilot:.4}\nG0 Z3.\nG0 X{safe:.4}").unwrap();
        features.push(LatheFeature::Bore {
            diameter_mm: inner[0][1] * 2.,
            end_z: inner.last().unwrap()[0],
        });
    }
    for &feature in &features {
        if let LatheFeature::Groove {
            start_z,
            end_z,
            diameter_mm,
        } = feature
        {
            writeln!(code, "{}\n{css}", tool(3, linux)).unwrap();
            groove(
                &mut code,
                opt.post,
                safe,
                start_z - 0.5,
                end_z + 0.5,
                diameter_mm,
            );
        }
    }
    let mut threads: Vec<_> = detected.into_iter().collect();
    for t in &opt.threads {
        threads.push(MetricThread::new(t.major_d, t.pitch, t.length, t.external)?)
    }
    let rpm =
        (opt.css_m_min as f32 * 1000. / (std::f32::consts::PI * stock)).min(opt.max_rpm as f32);
    let passes =
        ((stock - 2. * outer.iter().map(|p| p[1]).fold(f32::INFINITY, f32::min)) / 3.).ceil();
    let mut seconds = 60. / rpm * (length * (passes / 0.2 + 10.) + stock / 0.24);
    for t in threads {
        let band = if t.external { &outer } else { &inner };
        let crest = if t.external { t.major_mm } else { t.minor_mm };
        if band.len() < 2
            || band[1][0] > -t.length_mm + 0.001
            || band[..2].iter().any(|p| (2. * p[1] - crest).abs() > 0.025)
        {
            return Err("#REF! thread does not match front cylindrical land".into());
        }
        thread_cycle(&mut code, t, opt);
        writeln!(code, "G0 X{safe:.4}").unwrap();
        features.push(LatheFeature::Thread(t));
        seconds += 60.
            * (t.length_mm / t.pitch_mm + 2.)
            * ((t.depth_mm / 0.25).powi(2).ceil() + opt.spring_passes as f32)
            / opt.max_rpm.min(600) as f32;
    }
    for drill in &opt.cross_drills {
        if linux {
            return Err("#REF! LinuxCNC live spindle needs machine-specific configuration".into());
        }
        if !(-length..=0.).contains(&drill.z_mm)
            || !drill.c_deg.is_finite()
            || !drill.depth_mm.is_finite()
            || drill.depth_mm <= 0.
        {
            return Err("#REF! invalid cross drill".into());
        }
        let radius = outer
            .windows(2)
            .find(|p| p[0][0] >= drill.z_mm && p[1][0] <= drill.z_mm && p[0][0] > p[1][0])
            .map(|p| p[0][1] + (p[1][1] - p[0][1]) * (drill.z_mm - p[0][0]) / (p[1][0] - p[0][0]))
            .ok_or("#REF! missing drill land")?;
        if drill.depth_mm > 2. * radius {
            return Err("#REF! drill travel exceeds local diameter".into());
        }
        writeln!(code,"M05\nG98\nT0606\nM19\nM154\nG0 C{:.3}\nG0 Z{:.4}\nM133 P2000\nG1 X{:.4} F60.\nG0 X{safe:.4}\nM135\nM155\nG99",drill.c_deg,drill.z_mm,2.*(radius-drill.depth_mm)).unwrap();
        seconds += drill.depth_mm;
    }
    if opt.part_off {
        writeln!(code, "{}\n{css}", tool(3, linux)).unwrap();
        groove(&mut code, opt.post, safe, -length - 0.5, -length - 0.5, 0.);
    }
    code.push_str("M05\nM30\n");
    Ok(LatheProgram {
        outer_rz: outer,
        inner_rz: inner,
        features,
        gcode: code,
        cycle_time_s: seconds,
    })
}
