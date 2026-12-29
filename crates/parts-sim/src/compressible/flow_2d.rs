//! Cell-centred, body-fitted finite volumes. Each column spans the space
//! between two piecewise linear boundaries. No immersed-solid approximation.
use super::{
    Gas, State,
    dg_1d::minmod,
    hllc_flux,
    sa::{Grad, Sample, source, viscous},
};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FlowSpec {
    pub gas: Gas,
    pub inlet: State,
    pub length_m: f64,
    /// [lower, upper] y coordinates at each x face (nx + 1 pairs).
    pub walls_m: Vec<[f64; 2]>,
    pub rows: usize,
    /// Open upper boundary for an external wedge. Otherwise a duct.
    pub open_top: bool,
    pub outlet_pressure_pa: Option<f64>,
    /// Zero selects inviscid slip walls. Positive selects SA and no slip.
    pub kinematic_viscosity: f64,
    pub inlet_nu_tilde: f64,
    pub duration_s: f64,
}

impl FlowSpec {
    /// Unit-length external wedge with a uniform supersonic inlet.
    pub fn wedge(mach: f64, theta_rad: f64, nx: usize, ny: usize) -> Self {
        let gas = Gas::AIR;
        let p = 101325.;
        let rho = p / (gas.r * 288.15);
        let speed = mach * (gas.gamma * p / rho).sqrt();
        Self {
            gas,
            inlet: gas.state(rho, speed, 0., p),
            length_m: 1.,
            walls_m: (0..=nx)
                .map(|i| {
                    let y = theta_rad.tan() * i as f64 / nx as f64;
                    [y, y + 0.8]
                })
                .collect(),
            rows: ny,
            open_top: true,
            outlet_pressure_pa: None,
            kinematic_viscosity: 0.,
            inlet_nu_tilde: 0.,
            duration_s: 2.2 / speed,
        }
    }
}

#[derive(Clone, Debug)]
pub struct FlowSolution {
    pub nx: usize,
    pub ny: usize,
    /// Row-major, y increases with row index.
    pub states: Vec<State>,
    pub nu_tilde: Vec<f64>,
    pub peak_mach: f64,
    pub shock_pressure_jump_pa: f64,
    pub diagnostics: Vec<String>,
    pub steps: usize,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Boundary {
    Interior,
    Wall,
    Inlet,
    Outlet,
    Open,
}

struct Face {
    a: usize,
    b: usize,
    boundary: Boundary,
    normal: [f64; 2],
    length: f64,
    offset: [f64; 2],
    axis: usize,
    sign: f64,
}

struct Mesh {
    nx: usize,
    ny: usize,
    dx: f64,
    dy: Vec<f64>,
    slope: Vec<f64>,
    distance: Vec<f64>,
    faces: Vec<Face>,
}

impl Mesh {
    fn new(s: &FlowSpec) -> Self {
        let nx = s.walls_m.len() - 1;
        let ny = s.rows;
        let dx = s.length_m / nx as f64;
        let y = |i: usize, j: f64| {
            let [lo, hi] = s.walls_m[i];
            lo + (hi - lo) * j / ny as f64
        };
        let yc = |i: usize, j: f64| 0.5 * (y(i, j) + y(i + 1, j));
        let mut mesh = Self {
            nx,
            ny,
            dx,
            dy: vec![],
            slope: vec![],
            distance: vec![],
            faces: Vec::new(),
        };
        for j in 0..ny {
            for i in 0..nx {
                let k = j * nx + i;
                let mid = j as f64 + 0.5;
                let dy = yc(i, 1.) - yc(i, 0.);
                let slope = |row: f64| (y(i + 1, row) - y(i, row)) / dx;
                mesh.slope.push(slope(mid));
                mesh.dy.push(dy);
                let mut dist = dy * mid / slope(0.).hypot(1.);
                if !s.open_top {
                    dist = dist.min(dy * (ny as f64 - mid) / slope(ny as f64).hypot(1.));
                }
                mesh.distance.push(dist);
                if i == 0 {
                    mesh.faces.push(Face {
                        a: k,
                        b: k,
                        boundary: Boundary::Inlet,
                        normal: [-1., 0.],
                        length: y(0, 1.) - y(0, 0.),
                        offset: [-dx, 0.],
                        axis: 0,
                        sign: -1.,
                    });
                }
                let interior = i + 1 < nx;
                mesh.faces.push(Face {
                    a: k,
                    b: if interior { k + 1 } else { k },
                    boundary: if interior {
                        Boundary::Interior
                    } else {
                        Boundary::Outlet
                    },
                    normal: [1., 0.],
                    length: y(i + 1, 1.) - y(i + 1, 0.),
                    offset: [
                        dx,
                        if interior {
                            yc(i + 1, mid) - yc(i, mid)
                        } else {
                            0.
                        },
                    ],
                    axis: 0,
                    sign: 1.,
                });
                for sign in [-1., 1.] {
                    if sign < 0. && j > 0 {
                        continue;
                    }
                    let interior = sign > 0. && j + 1 < ny;
                    let boundary = if interior {
                        Boundary::Interior
                    } else if sign > 0. && s.open_top {
                        Boundary::Open
                    } else {
                        Boundary::Wall
                    };
                    let m = slope(mid + 0.5 * sign);
                    let h = m.hypot(1.);
                    mesh.faces.push(Face {
                        a: k,
                        b: if interior { k + nx } else { k },
                        boundary,
                        normal: [-sign * m / h, sign / h],
                        length: h * dx,
                        offset: [0., if interior { dy } else { 0.5 * sign * dy }],
                        axis: 1,
                        sign,
                    });
                }
            }
        }
        mesh
    }
}

#[derive(Default, Clone, Copy)]
struct Residual {
    q: State,
    nu: f64,
}

fn reconstruct(mesh: &Mesh, gas: Gas, u: &mut [Sample], slopes: &mut [[State; 2]], rans: bool) {
    for k in 0..u.len() {
        let i = k % mesh.nx;
        let j = k / mesh.nx;
        let v = u[k];
        let l = u[if i > 0 { k - 1 } else { k }];
        let r = u[if i + 1 < mesh.nx { k + 1 } else { k }];
        let b = u[if j > 0 { k - mesh.nx } else { k }];
        let t = u[if j + 1 < mesh.ny { k + mesh.nx } else { k }];
        for (axis, (a, c)) in [(l, r), (b, t)].into_iter().enumerate() {
            let delta = minmod(v.q - a.q, c.q - v.q, (c.q - a.q) * 0.5) * 0.5;
            slopes[k][axis] = if (v.q - delta).physical(gas) && (v.q + delta).physical(gas) {
                delta
            } else {
                State::default()
            };
        }
        if rans {
            let grad = |f: fn(Sample, Gas) -> f64| {
                let dy = (f(t, gas) - f(b, gas))
                    / (if j == 0 || j + 1 == mesh.ny { 1. } else { 2. } * mesh.dy[k]);
                let dx = (f(r, gas) - f(l, gas))
                    / (if i == 0 || i + 1 == mesh.nx { 1. } else { 2. } * mesh.dx);
                [dx - mesh.slope[k] * dy, dy]
            };
            u[k].grad = Grad {
                u: grad(|v, _| v.q.u()),
                v: grad(|v, _| v.q.v()),
                t: grad(|v, g| v.q.temperature(g)),
                nu: grad(|v, _| v.nu),
            };
        }
    }
}

fn residual(s: &FlowSpec, mesh: &Mesh, u: &[Sample], slopes: &[[State; 2]], rhs: &mut [Residual]) {
    let gas = s.gas;
    let kin = s.kinematic_viscosity;
    rhs.fill(Residual::default());
    for face in &mesh.faces {
        let Face {
            a,
            b,
            boundary,
            normal: n,
            length,
            offset,
            axis,
            sign,
        } = *face;
        let left = u[a].q + slopes[a][axis] * sign;
        let right = match boundary {
            Boundary::Interior => u[b].q - slopes[b][axis],
            Boundary::Inlet => s.inlet,
            Boundary::Outlet if left.mach(gas) < 1. && s.outlet_pressure_pa.is_some() => {
                gas.state(left.rho, left.u(), left.v(), s.outlet_pressure_pa.unwrap())
            }
            Boundary::Outlet | Boundary::Open => left,
            Boundary::Wall => {
                let impulse = 2. * left.rho * left.un(n);
                State {
                    mx: left.mx - impulse * n[0],
                    my: left.my - impulse * n[1],
                    ..left
                }
            }
        };
        let mut flux = hllc_flux(left, right, gas, n);
        if kin > 0. {
            let wall = boundary == Boundary::Wall;
            let mut diffusion = 0.;
            if wall || boundary == Boundary::Interior {
                let other = if wall {
                    Sample {
                        q: gas.state(left.rho, 0., 0., left.pressure(gas)),
                        nu: 0.,
                        grad: u[a].grad,
                    }
                } else {
                    u[b]
                };
                let (stress, d) = viscous(u[a], other, offset, n, kin, gas, wall);
                flux = flux - stress;
                diffusion = d;
            }
            // Material derivative in advective form. A uniform working variable
            // remains uniform under compression in the absence of sources.
            let upwind = if flux.rho >= 0. {
                u[a].nu
            } else if boundary == Boundary::Inlet {
                s.inlet_nu_tilde
            } else {
                u[b].nu
            };
            rhs[a].nu += length * (diffusion - flux.rho * (upwind - u[a].nu) / u[a].q.rho);
            if boundary == Boundary::Interior {
                rhs[b].nu -= length * (diffusion - flux.rho * (upwind - u[b].nu) / u[b].q.rho);
            }
        }
        rhs[a].q = rhs[a].q - flux * length;
        if boundary == Boundary::Interior {
            rhs[b].q = rhs[b].q + flux * length;
        }
    }
}

/// HLLC with MUSCL-minmod reconstruction and two-stage SSP-RK2. A rejected
/// step is retried at lower CFL, preserving shared face fluxes.
pub fn solve_flow_2d(s: &FlowSpec) -> Result<FlowSolution, &'static str> {
    if !s.gas.valid()
        || !s.inlet.physical(s.gas)
        || s.inlet.u() <= 0.
        || s.rows < 2
        || s.walls_m.len() < 3
        || s.walls_m
            .iter()
            .any(|[a, b]| !a.is_finite() || !b.is_finite() || a >= b)
        || ![s.length_m, s.duration_s]
            .iter()
            .all(|v| v.is_finite() && *v > 0.)
        || ![s.kinematic_viscosity, s.inlet_nu_tilde]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.)
        || s.outlet_pressure_pa
            .is_some_and(|p| !p.is_finite() || p <= 0.)
    {
        return Err("invalid flow geometry or conditions");
    }
    let mesh = Mesh::new(s);
    let count = mesh.nx * mesh.ny;
    let kin = s.kinematic_viscosity;
    let mut u = vec![
        Sample {
            q: s.inlet,
            nu: s.inlet_nu_tilde,
            grad: Grad::default()
        };
        count
    ];
    let mut stage = u.clone();
    let mut rhs = vec![Residual::default(); count];
    let mut slopes = vec![[State::default(); 2]; count];
    let mut time = 0.;
    let mut steps = 0;
    while time < s.duration_s {
        let mut rate: f64 = 0.;
        for (k, v) in u.iter().enumerate() {
            let c = v.q.sound_speed(s.gas);
            let m = mesh.slope[k];
            let dy = mesh.dy[k];
            let visc = if kin > 0. {
                8. * (kin + v.nu) * (1. / mesh.dx.powi(2) + (1. + m * m) / dy.powi(2))
            } else {
                0.
            };
            rate = rate.max(
                (v.q.u().abs() + c) / mesh.dx
                    + ((v.q.v() - m * v.q.u()).abs() + c * m.hypot(1.)) / dy
                    + visc,
            );
        }
        let mut dt = (0.62 / rate).min(s.duration_s - time);
        'retry: loop {
            if time + dt <= time || steps >= 200_000 {
                return Err("2D time step stalled");
            }
            stage.copy_from_slice(&u);
            for alpha in [1., 0.5] {
                reconstruct(&mesh, s.gas, &mut stage, &mut slopes, kin > 0.);
                residual(s, &mesh, &stage, &slopes, &mut rhs);
                for k in 0..count {
                    let vol = mesh.dx * mesh.dy[k];
                    let v = stage[k];
                    stage[k].q = u[k].q * (1. - alpha) + (v.q + rhs[k].q * (dt / vol)) * alpha;
                    if kin > 0. {
                        let src = source(v.grad, v.nu, kin, mesh.distance[k]);
                        stage[k].nu =
                            u[k].nu * (1. - alpha) + (v.nu + dt * (rhs[k].nu / vol + src)) * alpha;
                    }
                    if !stage[k].q.physical(s.gas) || stage[k].nu < 0. || !stage[k].nu.is_finite() {
                        dt *= 0.5;
                        continue 'retry;
                    }
                }
            }
            break;
        }
        std::mem::swap(&mut u, &mut stage);
        time += dt;
        steps += 1;
    }
    let peak_mach = u.iter().map(|v| v.q.mach(s.gas)).fold(0., f64::max);
    let mut shock_pressure_jump_pa: f64 = 0.;
    // Search along streamwise rows for a resolved supersonic compression,
    // measuring the jump across the numerical shock thickness.
    for row in u.chunks(mesh.nx) {
        for (i, v) in row.iter().enumerate() {
            let post = row[(i + 6).min(mesh.nx - 1)].q;
            let p = v.q.pressure(s.gas);
            if v.q.mach(s.gas) > 1. && post.u() < v.q.u() && post.pressure(s.gas) > 1.15 * p {
                shock_pressure_jump_pa = shock_pressure_jump_pa.max(post.pressure(s.gas) - p);
            }
        }
    }
    let diagnostics = if shock_pressure_jump_pa > 0. {
        vec!["#SHOCK!".into()]
    } else {
        vec![]
    };
    Ok(FlowSolution {
        nx: mesh.nx,
        ny: mesh.ny,
        states: u.iter().map(|v| v.q).collect(),
        nu_tilde: u.iter().map(|v| v.nu).collect(),
        peak_mach,
        shock_pressure_jump_pa,
        diagnostics,
        steps,
    })
}
