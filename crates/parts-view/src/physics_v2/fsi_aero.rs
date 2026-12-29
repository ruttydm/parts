#![forbid(unsafe_code)]

//! Reduced-order preliminary sizing. A coarse stationary D3Q19 tunnel supplies a pressure
//! drag correction to a constant-chord blade model. This is not a rotating CFD simulation.
//! RPM zero selects a fixed cantilever wing with the specified half-span and incidence.

use super::{Cell, dispatch};
use crate::{ComputeBackend, GpuPhysicsCompute, LbmGpuConfig};
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use std::f32::consts::{PI, TAU};

#[derive(Debug, Clone, Copy)]
pub struct AeroFluidSpec {
    pub density_kg_m3: f32,
    /// Reference speed for the flutter margin. Independent of the rotor inflow.
    pub cruise_mps: f32,
    pub axial_mps: f32,
}
impl Default for AeroFluidSpec {
    fn default() -> Self {
        Self {
            density_kg_m3: 1.225,
            cruise_mps: 20.,
            axial_mps: 0.,
        }
    }
}
#[derive(Debug, Clone, Copy)]
pub struct PropellerBladeSpec {
    pub rpm: f32,
    pub blade_count: u32,
    pub radius_mm: f32,
    pub chord_mm: f32,
    pub pitch_deg: f32,
    pub thickness_mm: f32,
    pub young_gpa: f32,
    pub density_kg_m3: f32,
}
impl Default for PropellerBladeSpec {
    fn default() -> Self {
        Self {
            rpm: 6000.,
            blade_count: 2,
            radius_mm: 100.,
            chord_mm: 18.,
            pitch_deg: 14.,
            thickness_mm: 3.,
            young_gpa: 8.,
            density_kg_m3: 1200.,
        }
    }
}
#[derive(Debug, Clone, Copy)]
pub struct AeroPolarPoint {
    pub alpha_deg: f32,
    pub cl: f32,
    pub cd: f32,
}
#[derive(Debug, Clone)]
pub struct FsiAeroReport {
    pub cl: f32,
    pub cd: f32,
    pub polar: Vec<AeroPolarPoint>,
    pub lift_n: f32,
    pub drag_n: f32,
    pub thrust_n: f32,
    pub shaft_torque_nm: f32,
    pub hover_efficiency_g_per_w: f32,
    pub tip_deflection_mm: f32,
    pub flutter_speed_mps: f32,
    pub flutter_margin: f32,
    pub pressure_drag_coefficient: f32,
    pub backend: ComputeBackend,
    pub diagnostic: Option<&'static str>,
}

// Each invocation solves annular momentum balance and updates elastic twist.
// Input = tangential speed, free stream, radial position, twist (radians).
pub const FSI_AERO_WGSL: &str = r#"
@group(0) @binding(0) var<storage,read> elements:array<vec4<f32>>;
@group(0) @binding(1) var<storage,read_write> next:array<vec4<f32>>;
@group(0) @binding(2) var<storage,read> cfg:array<vec4<f32>>;
@group(0) @binding(3) var<storage,read_write> loads:array<vec4<f32>>;
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id:vec3<u32>){
    let i=id.x;
    if i>=32u {return;}
    let e=elements[i];
    let b=cfg[0];
    let f=cfg[1];
    var lo=0.;
    var hi=e.x;
    var load=vec4<f32>(0.);
    for(var k=0;k<22;k++){
        let vi=(lo+hi)*0.5;
        let v=e.y+vi;
        let phi=select(0.,atan2(v,max(e.x,0.000001)),e.x>0.);
        let cl=clamp(f.x*(b.x-e.w-phi),-1.4,1.4);
        let cd=f.y+f.z*cl*cl;
        let q=0.5*b.y*(e.x*e.x+v*v)*b.z;
        let normal=q*(cl*cos(phi)-cd*sin(phi));
        let tangential=q*(cl*sin(phi)+cd*cos(phi));
        load=vec4<f32>(normal,tangential,cl,cd);
        if normal*b.w>12.5663706*b.y*e.z*v*vi {lo=vi;}else{hi=vi;}
    }
    loads[i]=load;
    next[i]=vec4<f32>(e.xyz,0.5*(e.w+load.x*e.z*e.z*f.w));
}
"#;

fn blade_step(e: Cell, b: Cell, f: Cell) -> (Cell, Cell) {
    let (mut lo, mut hi) = (0., e[0]);
    let mut load = [0.; 4];
    for _ in 0..22 {
        let vi = (lo + hi) * 0.5;
        let v = e[1] + vi;
        let phi = if e[0] > 0. { v.atan2(e[0]) } else { 0. };
        let cl = (f[0] * (b[0] - e[3] - phi)).clamp(-1.4, 1.4);
        let cd = f[1] + f[2] * cl * cl;
        let q = 0.5 * b[1] * (e[0] * e[0] + v * v) * b[2];
        let (s, c) = phi.sin_cos();
        load = [q * (cl * c - cd * s), q * (cl * s + cd * c), cl, cd];
        if load[0] * b[3] > 4. * PI * b[1] * e[2] * v * vi {
            lo = vi
        } else {
            hi = vi
        }
    }
    (
        load,
        [
            e[0],
            e[1],
            e[2],
            0.5 * (e[3] + load[0] * e[2] * e[2] * f[3]),
        ],
    )
}

// Pressure coefficient integrated across exposed X-normal voxel faces. The tunnel
// spans twice the longest bounding dimension and uses the existing air scaling.
fn tunnel(mesh: &SceneMesh, engine: &GpuPhysicsCompute) -> Result<f32, String> {
    super::validate_mesh(mesh)?;
    let bvh = MeshBvh::from_scene(mesh);
    let extent = bvh.bounds().size();
    let dx = extent.x.max(extent.y).max(extent.z) / 8.;
    if bvh.is_empty() || !dx.is_finite() || dx <= 0. {
        return Err("#SOLID! missing aerodynamic mesh".into());
    }
    let mut cfg = LbmGpuConfig {
        nx: 20,
        ny: 16,
        nz: 16,
        dx_mm: dx,
        u_inlet_lat: 0.055,
        tau: 0.8,
        steps: 48,
        solid_mask: vec![0; 20 * 16 * 16],
    };
    for (i, mask) in cfg.solid_mask.iter_mut().enumerate() {
        let p = bvh.bounds().center().add(
            Vec3::new(
                (i % 20) as f32 - 9.5,
                ((i / 20) % 16) as f32 - 7.5,
                (i / 320) as f32 - 7.5,
            )
            .scale(dx),
        );
        *mask = u32::from(
            bvh.point_inside(p)
                || [Vec3::X, Vec3::Y, Vec3::Z].iter().any(|&axis| {
                    bvh.ray_cast(p.sub(axis.scale(dx * 0.5)), axis, 0., dx)
                        .is_some()
                }),
        );
    }
    let field = engine.run_lbm_d3q19(&cfg)?;
    let mut dp = 0.;
    let mut count = 0;
    for (i, &solid) in cfg.solid_mask.iter().enumerate() {
        if solid == 0 {
            continue;
        }
        if cfg.solid_mask[i - 1] == 0 {
            dp += field.pressure_pa[i - 1];
            count += 1;
        }
        if cfg.solid_mask[i + 1] == 0 {
            dp -= field.pressure_pa[i + 1];
        }
    }
    if count == 0 || !dp.is_finite() {
        return Err("#APPROX! unresolved tunnel geometry".into());
    }
    let inlet = cfg.u_inlet_lat * 1.516e-5 / (((cfg.tau - 0.5) / 3.) * dx * 0.001);
    let reference = extent.x.max(extent.y) * extent.y.max(extent.z);
    Ok((dp * dx * dx / (reference.max(dx * dx) * 0.5 * 1.204 * inlet * inlet)).max(0.))
}

// First bending/torsion typical section. 1% modal damping, elastic axis at 35%,
// aerodynamic center at 25%, CG at 50% chord. Locate the first loss of stability
// of det(M s² + C s + K) by the quartic Routh-Hurwitz test.
fn critical_speed(
    b: &PropellerBladeSpec,
    rho: f32,
    slope: f32,
    ei: f32,
    gj: f32,
) -> Result<f32, String> {
    let l = b.radius_mm as f64 * 1e-3;
    let c = b.chord_mm as f64 * 1e-3;
    let m = b.density_kg_m3 as f64 * c * b.thickness_mm as f64 * 1e-3 * l * 0.236;
    let s = m * 0.15 * c;
    let inertia = m * c * c / 12. + s * s / m;
    let kh = 3. * ei as f64 / l.powi(3);
    let kt = gj as f64 / l;
    let dh = 0.02 * (kh * m).sqrt();
    let dt = 0.02 * (kt * inertia).sqrt();
    let e = 0.1 * c;
    let stable = |v: f64| {
        let a = 0.5 * rho as f64 * v * c * l * slope as f64;
        let k = kt - e * a * v;
        let a4 = m * inertia - s * s;
        let a3 = m * dt + (dh + a) * inertia + s * e * a;
        let a2 = m * k + (dh + a) * dt + kh * inertia - s * a * v;
        let a1 = (dh + a) * k + kh * dt + e * a * a * v;
        let a0 = kh * k;
        a0 > 0. && a1 > 0. && a3 * a2 * a1 > a4 * a1 * a1 + a3 * a3 * a0
    };
    let (mut lo, mut hi) = (0., 1.);
    while stable(hi) && hi < 1e6 {
        lo = hi;
        hi *= 1.1;
    }
    if stable(hi) {
        return Err("#APPROX! no flutter bracket".into());
    }
    for _ in 0..36 {
        let mid = (lo + hi) * 0.5;
        if stable(mid) { lo = mid } else { hi = mid }
    }
    Ok(hi as f32)
}

pub fn analyze_fsi_aero(
    mesh: &SceneMesh,
    fluid: &AeroFluidSpec,
    blade: &PropellerBladeSpec,
) -> Result<FsiAeroReport, String> {
    solve(mesh, fluid, blade, &GpuPhysicsCompute::cpu_only())
}
pub fn analyze_fsi_aero_gpu(
    mesh: &SceneMesh,
    fluid: &AeroFluidSpec,
    blade: &PropellerBladeSpec,
) -> Result<FsiAeroReport, String> {
    solve(mesh, fluid, blade, &GpuPhysicsCompute::new())
        .or_else(|_| analyze_fsi_aero(mesh, fluid, blade))
}

fn solve(
    mesh: &SceneMesh,
    fluid: &AeroFluidSpec,
    b: &PropellerBladeSpec,
    engine: &GpuPhysicsCompute,
) -> Result<FsiAeroReport, String> {
    if [
        fluid.density_kg_m3,
        fluid.cruise_mps,
        b.radius_mm,
        b.chord_mm,
        b.thickness_mm,
        b.young_gpa,
        b.density_kg_m3,
    ]
    .iter()
    .any(|v| !v.is_finite() || *v <= 0.)
        || !(0.0..=90.0).contains(&b.pitch_deg.abs())
        || !fluid.axial_mps.is_finite()
        || fluid.axial_mps < 0.
        || !b.rpm.is_finite()
        || b.rpm < 0.
        || b.blade_count == 0
    {
        return Err("invalid blade dimensions, material or flow".into());
    }
    let pressure = tunnel(mesh, engine)?;
    let l = b.radius_mm * 0.001;
    let c = b.chord_mm * 0.001;
    let t = b.thickness_mm * 0.001;
    let ei = b.young_gpa * 1e9 * c * t.powi(3) / 12.;
    let gj = ei * 4. / 2.66;
    let ar = 2. * l / c;
    let slope = TAU / (1. + 2. / ar);
    let f = [
        slope,
        0.012 + pressure,
        1. / (PI * 0.85 * ar),
        0.05 * c / gj,
    ];
    let cfg = [
        b.pitch_deg.to_radians(),
        fluid.density_kg_m3,
        c,
        b.blade_count as f32,
    ];
    let omega = b.rpm * TAU / 60.;
    let dr = l / 32.;
    let mut elements: Vec<Cell> = (0..32)
        .map(|i| {
            let r = (i as f32 + 0.5) * dr;
            [
                omega * r,
                if omega == 0. {
                    fluid.cruise_mps
                } else {
                    fluid.axial_mps
                },
                r,
                0.,
            ]
        })
        .collect();
    let mut loads = [[0.; 4]; 32];
    if engine.backend() == ComputeBackend::WgpuGpu {
        dispatch(FSI_AERO_WGSL, &elements, &[cfg, f], &mut loads, 10)?;
    } else {
        for _ in 0..10 {
            for (load, e) in loads.iter_mut().zip(&mut elements) {
                (*load, *e) = blade_step(*e, cfg, f);
            }
        }
    }
    let (mut lift, mut drag, mut torque, mut deflection, mut cl, mut cd) = (0., 0., 0., 0., 0., 0.);
    for ([normal, tangent, local_cl, local_cd], e) in loads.into_iter().zip(elements) {
        let r = e[2];
        lift += normal * dr * cfg[3];
        drag += tangent * dr * cfg[3];
        torque += tangent * r * dr * cfg[3];
        deflection += normal * dr * r * r * (3. * l - r) / (6. * ei);
        cl += local_cl / 32.;
        cd += local_cd / 32.;
    }
    let critical = critical_speed(b, fluid.density_kg_m3, slope, ei, gj)?;
    let margin = critical / fluid.cruise_mps;
    let polar = (-20..=20)
        .map(|a| {
            let alpha_deg = a as f32;
            let cl = (alpha_deg.to_radians() * slope).clamp(-1.4, 1.4);
            AeroPolarPoint {
                alpha_deg,
                cl,
                cd: f[1] + f[2] * cl * cl,
            }
        })
        .collect();
    if [lift, drag, torque, deflection, critical, margin]
        .iter()
        .any(|x| !x.is_finite())
    {
        return Err("#APPROX! non-finite load".into());
    }
    Ok(FsiAeroReport {
        cl,
        cd,
        polar,
        lift_n: lift,
        drag_n: drag,
        thrust_n: if omega > 0. { lift } else { 0. },
        shaft_torque_nm: if omega > 0. { torque } else { 0. },
        hover_efficiency_g_per_w: if torque * omega > 0. && fluid.axial_mps == 0. {
            lift.max(0.) * 1000. / (9.80665 * torque * omega)
        } else {
            0.
        },
        tip_deflection_mm: deflection * 1000.,
        flutter_speed_mps: critical,
        flutter_margin: margin,
        pressure_drag_coefficient: pressure,
        backend: engine.backend(),
        diagnostic: if margin <= 1. {
            Some("#FLUTTER!")
        } else if deflection.abs() > 0.1 * l || omega * l > 103. {
            Some("#APPROX!")
        } else {
            None
        },
    })
}
