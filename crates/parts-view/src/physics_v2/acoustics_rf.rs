#![forbid(unsafe_code)]

//! Compact acoustic transfer and antenna clearance screens. RF loss and mismatch
//! are geometric estimates. They do not model tuned feeds or solve Maxwell's equations.

use super::{Cell, RaySegment, direction, dispatch, face_path, validate_axis};
use crate::ComputeBackend;
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use std::collections::BTreeSet;
use std::f32::consts::TAU;

#[derive(Debug, Clone, Copy)]
pub struct AcousticSourceSpec {
    pub origin: Vec3,
    pub rpm: f32,
    pub blade_count: u32,
    /// Free-field RMS pressure in Pa measured at one metre.
    pub reference_pa_1m: f32,
    pub cell_mm: f32,
    /// Cavity volume (cm³), neck area (mm²), effective neck length (mm).
    pub helmholtz: Option<(f32, f32, f32)>,
}
impl Default for AcousticSourceSpec {
    fn default() -> Self {
        Self {
            origin: Vec3::ZERO,
            rpm: 12000.,
            blade_count: 3,
            reference_pa_1m: 0.1,
            cell_mm: 10.,
            helmholtz: None,
        }
    }
}
#[derive(Debug, Clone)]
pub struct AcousticReport {
    pub peak_spl_dba_1m: f32,
    pub dominant_hz: f32,
    pub blade_pass_hz: f32,
    pub helmholtz_hz: Option<f32>,
    pub insertion_loss_db: f32,
    pub backend: ComputeBackend,
    pub probe_pressure_pa: Vec<f32>,
    pub dt_s: f32,
}

// Stored velocity = acoustic impedance times particle velocity. State = (p, ux, uy, uz).
// Positive cell faces carry staggered velocities. Each invocation reconstructs incoming
// half-step fluxes locally, avoiding cross-workgroup reads of the new state.
pub const FDTD_WAVE_WGSL: &str = r#"
@group(0) @binding(0) var<storage,read> prev:array<vec4<f32>>;
@group(0) @binding(1) var<storage,read_write> next:array<vec4<f32>>;
@group(0) @binding(2) var<storage,read> coeff:array<vec4<f32>>;
@group(0) @binding(3) var<storage,read_write> history:array<vec4<f32>>;
fn flux(i:u32, step:u32, k:u32)->f32 {
    return coeff[i][k]*(prev[i][k+1u]+0.5*(prev[i].x-prev[i+step].x));
}
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id:vec3<u32>){
    let i=id.x;
    let n=u32(coeff[0].x);
    let slice=n*n;
    if i>=slice*n {return;}
    let t=u32(prev[0].x);
    if i==0u {next[i]=vec4<f32>(f32(t+1u),0.,0.,0.);return;}
    if coeff[i].w==0. {next[i]=vec4<f32>(0.);return;}
    let u=vec3<f32>(flux(i,1u,0u),flux(i,n,1u),flux(i,slice,2u));
    let incoming=vec3<f32>(flux(i-1u,1u,0u),flux(i-n,n,1u),flux(i-slice,slice,2u));
    var p=(prev[i].x-0.5*dot(u-incoming,vec3<f32>(1.)))*coeff[i].w;
    if i==u32(coeff[0].y) {p+=history[t].x;}
    if i==u32(coeff[0].z) {history[t].y=p;}
    next[i]=vec4<f32>(p,u);
}
"#;

const N: usize = 25;
const SOURCE: usize = N * N * N / 2;
const PROBE: usize = SOURCE + 8;
const STRIDES: [usize; 3] = [1, N, N * N];

fn coefficients(bvh: &MeshBvh, s: &AcousticSourceSpec) -> Vec<Cell> {
    let mut c = vec![[0.; 4]; N * N * N];
    c[0] = [N as f32, SOURCE as f32, PROBE as f32, 0.];
    for (i, cell) in c.iter_mut().enumerate().skip(1) {
        let xyz = [i % N, (i / N) % N, i / (N * N)];
        let edge = xyz.iter().map(|&x| x.min(N - 1 - x)).min().unwrap();
        if edge == 0 {
            continue;
        }
        let pos = s.origin.add(Vec3::from_array(
            xyz.map(|x| (x as f32 - (N / 2) as f32) * s.cell_mm),
        ));
        // Quadratic sponge at the outside of the computational domain.
        let damp = 1. - 0.045 * (4usize.saturating_sub(edge) as f32).powi(2);
        cell[3] = damp;
        for (k, axis) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
            if bvh.ray_cast(pos, axis, 0., s.cell_mm + 1e-5).is_none() {
                cell[k] = damp;
            }
        }
    }
    c
}

fn propagate(c: &[Cell], drive: &[f32], gpu: bool) -> Result<Vec<f32>, String> {
    let mut prev = vec![[0.; 4]; c.len()];
    if gpu {
        let mut history: Vec<_> = drive.iter().map(|&p| [p, 0., 0., 0.]).collect();
        dispatch(FDTD_WAVE_WGSL, &prev, c, &mut history, drive.len())?;
        return Ok(history.iter().map(|r| r[1]).collect());
    }
    let mut next = prev.clone();
    let mut history = Vec::with_capacity(drive.len());
    for &source in drive {
        for i in 1..c.len() {
            if c[i][3] == 0. {
                continue;
            }
            for (k, step) in STRIDES.into_iter().enumerate() {
                next[i][k + 1] =
                    c[i][k] * (prev[i][k + 1] + 0.5 * (prev[i][0] - prev[i + step][0]));
            }
        }
        for i in 1..c.len() {
            if c[i][3] == 0. {
                continue;
            }
            let mut div = 0.;
            for (k, step) in STRIDES.into_iter().enumerate() {
                div += next[i][k + 1] - next[i - step][k + 1];
            }
            next[i][0] = (prev[i][0] - 0.5 * div) * c[i][3];
        }
        next[SOURCE][0] += source;
        history.push(next[PROBE][0]);
        std::mem::swap(&mut prev, &mut next);
    }
    Ok(history)
}

fn a_weight(f: f32) -> f32 {
    let f = f * f;
    let r = 12194_f32.powi(2) * f * f
        / ((f + 20.6_f32.powi(2))
            * ((f + 107.7_f32.powi(2)) * (f + 737.9_f32.powi(2))).sqrt()
            * (f + 12194_f32.powi(2)));
    2. + 20. * r.log10()
}

/// Compact duct along +X. The receiver is eight cells downstream. Transfer relative
/// to an identical empty grid scales the calibrated one-metre pressure. A supplied
/// Helmholtz mode is excited alongside the blade tone. Resolve at least 8 cells/wave.
pub fn analyze_acoustics_fdtd(
    mesh: &SceneMesh,
    s: &AcousticSourceSpec,
) -> Result<AcousticReport, String> {
    acoustic_solve(mesh, s, false)
}

pub fn analyze_acoustics_fdtd_gpu(
    mesh: &SceneMesh,
    s: &AcousticSourceSpec,
) -> Result<AcousticReport, String> {
    acoustic_solve(mesh, s, true).or_else(|_| acoustic_solve(mesh, s, false))
}

fn acoustic_solve(
    mesh: &SceneMesh,
    s: &AcousticSourceSpec,
    gpu: bool,
) -> Result<AcousticReport, String> {
    super::validate_mesh(mesh)?;
    validate_axis(s.origin, Vec3::X)?;
    if !s.rpm.is_finite()
        || s.rpm < 0.
        || !s.cell_mm.is_finite()
        || s.cell_mm <= 0.
        || !s.reference_pa_1m.is_finite()
        || s.reference_pa_1m <= 0.
    {
        return Err("invalid source or grid".into());
    }
    let bpf = s.rpm * s.blade_count as f32 / 60.;
    let helm = s
        .helmholtz
        .map(|(v, a, l)| 343. / TAU * (a * 1e-6 / (v * 1e-6 * l * 1e-3)).sqrt());
    if let Some((v, a, l)) = s.helmholtz
        && [v, a, l].iter().any(|x| !x.is_finite() || *x <= 0.)
    {
        return Err("invalid cavity dimensions".into());
    }
    let mut tones = vec![];
    if bpf > 0. {
        tones.push(bpf);
    }
    if let Some(f) = helm
        && (f - bpf).abs() > 0.01
    {
        tones.push(f);
    }
    let dt = s.cell_mm * 0.001 * 0.5 / 343.;
    if tones.is_empty() || tones.iter().any(|f| !(0.001..=0.0625).contains(&(dt * f))) {
        return Err(
            "#APPROX! choose a cell size resolving 16–1000 steps per acoustic cycle".into(),
        );
    }
    let empty = coefficients(&MeshBvh::from_scene(&SceneMesh::default()), s);
    let walls = coefficients(&MeshBvh::from_scene(mesh), s);
    let mut best = f32::NEG_INFINITY;
    let mut report = None;
    for f in tones {
        let period = (1. / (dt * f)).ceil() as usize;
        let drive: Vec<_> = (0..period * 4)
            .map(|i| (TAU * dt * f * i as f32).sin())
            .collect();
        let free = propagate(&empty, &drive, gpu)?;
        let mut signal = propagate(&walls, &drive, gpu)?;
        let rms = |x: &[f32]| {
            (x[2 * period..].iter().map(|p| p * p).sum::<f32>() / (2 * period) as f32).sqrt()
        };
        let reference = rms(&free);
        if !reference.is_finite() || reference <= 0. || !rms(&signal).is_finite() {
            return Err("#APPROX! invalid pressure transfer".into());
        }
        let loss = -20. * (rms(&signal) / reference).max(1e-9).log10();
        for p in &mut signal {
            *p *= s.reference_pa_1m / reference;
        }
        let peak = signal.iter().map(|p| p.abs()).fold(0., f32::max);
        let level = 20. * (peak.max(1e-12) / 2e-5).log10() + a_weight(f);
        if level > best {
            best = level;
            report = Some(AcousticReport {
                peak_spl_dba_1m: level,
                dominant_hz: f,
                blade_pass_hz: bpf,
                helmholtz_hz: helm,
                insertion_loss_db: loss,
                backend: if gpu {
                    ComputeBackend::WgpuGpu
                } else {
                    ComputeBackend::CpuFallback
                },
                probe_pressure_pa: signal,
                dt_s: dt,
            });
        }
    }
    report.ok_or_else(|| "#APPROX! no resolved acoustic response".into())
}

#[derive(Debug, Clone, Copy)]
pub struct RfAntennaSpec {
    pub feed: Vec3,
    pub axis: Vec3,
    pub frequency_ghz: f32,
    pub samples: u32,
    /// Local line-of-sight link distance, used for the first Fresnel zone.
    pub link_mm: f32,
}
impl Default for RfAntennaSpec {
    fn default() -> Self {
        Self {
            feed: Vec3::ZERO,
            axis: Vec3::Z,
            frequency_ghz: 2.4,
            samples: 2048,
            link_mm: 1000.,
        }
    }
}
#[derive(Debug, Clone)]
pub struct RfKeepoutReport {
    pub reactive_radius_mm: f32,
    pub fresnel_radius_mm: f32,
    pub sky_view_percent: f32,
    pub gain_attenuation_db: f32,
    pub vswr: f32,
    pub offending_faces: Vec<String>,
    pub diagnostic: Option<&'static str>,
    pub rays: Vec<RaySegment>,
}

fn conductive(name: &str) -> Result<bool, String> {
    let name = name.to_ascii_lowercase();
    if [
        "6061", "7075", "alum", "steel", "copper", "carbon", "-cf", "cf-", "brass", "titanium",
        "metal",
    ]
    .iter()
    .any(|word| name.contains(word))
        || name == "cf"
    {
        Ok(true)
    } else if [
        "plastic",
        "petg",
        "pla",
        "polycarbonate",
        "pc",
        "abs",
        "pa6",
        "pa12",
        "nylon",
        "asa",
        "tpu",
        "pvc",
        "glass",
        "pmma",
        "acrylic",
        "ptfe",
        "resin",
        "fr4",
        "wood",
        "air",
    ]
    .iter()
    .any(|word| name.contains(word))
    {
        Ok(false)
    } else {
        Err(format!("#REF! unclassified RF material {name}"))
    }
}

/// Exact point-to-triangle clearance catches even sub-sample conductors behind the feed.
fn distance(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f32 {
    let n = b.sub(a).cross(c.sub(a));
    let edges = [(a, b), (b, c), (c, a)];
    if n.len_sq() > 1e-12
        && edges
            .iter()
            .all(|(x, y)| y.sub(*x).cross(p.sub(*x)).dot(n) >= 0.)
    {
        return p.sub(a).dot(n.normalize()).abs();
    }
    edges
        .iter()
        .map(|&(x, y)| {
            let d = y.sub(x);
            let t = (p.sub(x).dot(d) / d.len_sq().max(1e-12)).clamp(0., 1.);
            p.sub(x.add(d.scale(t))).len()
        })
        .fold(f32::INFINITY, f32::min)
}

pub fn analyze_rf_keepout(mesh: &SceneMesh, s: &RfAntennaSpec) -> Result<RfKeepoutReport, String> {
    super::validate_mesh(mesh)?;
    validate_axis(s.feed, s.axis)?;
    if !(0.01..=100.).contains(&s.frequency_ghz)
        || !(1..=65536).contains(&s.samples)
        || !s.link_mm.is_finite()
        || s.link_mm <= 0.
    {
        return Err("invalid RF frequency, distance or sample count".into());
    }
    let lambda = 299.792_45 / s.frequency_ghz;
    let reactive = lambda / TAU;
    let fresnel = 0.5 * (lambda * s.link_mm).sqrt();
    let radius = fresnel.max(reactive);
    let mut metal = BTreeSet::new();
    for p in &mesh.parts {
        if p.material.trim().is_empty() {
            return Err("#REF! missing RF material".into());
        }
        if conductive(&p.material)? {
            metal.insert(p.part_id);
        }
    }
    let bvh = MeshBvh::from_scene(mesh);
    let mut faces = BTreeSet::new();
    let mut closest = reactive;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v = mesh.vertices[tri[0] as usize];
        if !mesh.parts.iter().any(|p| p.part_id == v.part_id) {
            return Err("#REF! missing RF part".into());
        }
        if !metal.contains(&v.part_id) {
            continue;
        }
        let [a, b, c] =
            [tri[0], tri[1], tri[2]].map(|i| Vec3::from_array(mesh.vertices[i as usize].pos));
        let d = distance(s.feed, a, b, c);
        if d < reactive {
            faces.insert(face_path(mesh, v.face_id));
            closest = closest.min(d);
        }
    }
    let mut blocked = 0;
    let mut rays = vec![];
    for i in 0..s.samples {
        let dir = direction(s.axis, 0., i, s.samples);
        let hit = bvh
            .ray_hits_all(s.feed, dir, 0., radius)
            .into_iter()
            .filter(|h| metal.contains(&h.part_id))
            .min_by(|a, b| a.t.total_cmp(&b.t));
        let (end, color) = if let Some(h) = hit {
            blocked += 1;
            faces.insert(face_path(mesh, h.face_id));
            (h.point, [1., 0.16, 0.1])
        } else {
            (s.feed.add(dir.scale(radius)), [0.1, 0.8, 1.])
        };
        if i % s.samples.div_ceil(256) == 0 {
            rays.push((s.feed.to_array(), end.to_array(), color))
        }
    }
    let sky = 1. - blocked as f32 / s.samples as f32;
    // Screening heuristic: linear proximity drives the reflection coefficient. Combine
    // mismatch and solid-angle blockage in the power domain with a 60 dB floor.
    let gamma = 0.8 * (1. - closest / reactive);
    Ok(RfKeepoutReport {
        reactive_radius_mm: reactive,
        fresnel_radius_mm: fresnel,
        sky_view_percent: 100. * sky,
        gain_attenuation_db: -10. * (sky * (1. - gamma * gamma)).max(1e-6).log10(),
        vswr: (1. + gamma) / (1. - gamma),
        offending_faces: faces.into_iter().collect(),
        diagnostic: (closest < reactive || sky < 0.8).then_some("#RF_BLOCKED!"),
        rays,
    })
}
