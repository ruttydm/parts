//! Periodic D2Q9 and square-grid VOF compute kernels. Dispatch ceil(nx/8)
//! by ceil(ny/8). Bind distinct source/destination buffers and swap between
//! steps. Populations use cell-major order, fractions use one f32 per cell.
//! VOF writes (new alpha, curvature, Fx, Fy). Courant numbers must have
//! L1 norm <= 1. The solid mask and adhesion parameter apply to LBM only.
pub const MULTIPHASE_VOF_WGSL: &str = r#"
struct Params {
    size: vec2<u32>,
    rho0: f32,
    cohesion: f32,
    tau: f32,
    adhesion: f32,
    dx: f32,
    gamma: f32,
    courant: vec2<f32>,
    padding: vec2<f32>,
}
@group(0) @binding(0) var<uniform> cfg: Params;
@group(0) @binding(1) var<storage, read> f_in: array<f32>;
@group(0) @binding(2) var<storage, read_write> f_out: array<f32>;
@group(0) @binding(3) var<storage, read> solid: array<u32>;
@group(0) @binding(4) var<storage, read> alpha: array<f32>;
@group(0) @binding(5) var<storage, read_write> vof_out: array<vec4<f32>>;

const dirs = array<vec2<i32>,9>(
    vec2<i32>(0,0), vec2<i32>(1,0), vec2<i32>(-1,0),
    vec2<i32>(0,1), vec2<i32>(0,-1), vec2<i32>(1,1),
    vec2<i32>(-1,-1), vec2<i32>(1,-1), vec2<i32>(-1,1));
const w = array<f32,9>(4.0/9.0,1.0/9.0,1.0/9.0,1.0/9.0,1.0/9.0,
                      1.0/36.0,1.0/36.0,1.0/36.0,1.0/36.0);
const opp = array<u32,9>(0u,2u,1u,4u,3u,6u,5u,8u,7u);
fn cell(p: vec2<i32>) -> u32 {
    let n = vec2<i32>(cfg.size);
    let pos = (p+n)%n;
    return u32(pos.y)*cfg.size.x+u32(pos.x);
}
fn density(j:u32) -> f32 {
    var r = 0.0;
    for (var k=0u; k<9u; k++) { r += f_in[j*9u+k]; }
    return r;
}
fn potential(r:f32) -> f32 {
    return cfg.rho0*(1.0-exp(-r/cfg.rho0));
}
@compute @workgroup_size(8,8,1)
fn shan_chen_step(@builtin(global_invocation_id) id:vec3<u32>) {
    if (any(id.xy>=cfg.size)) { return; }
    let p = vec2<i32>(id.xy);
    let i = cell(p);
    if (solid[i]!=0u) { return; }
    let rho = density(i);
    var momentum = vec2<f32>(0.0);
    var force = vec2<f32>(0.0);
    for (var k=1u; k<9u; k++) {
        let c = vec2<f32>(dirs[k]);
        let j = cell(p+dirs[k]);
        var interaction = cfg.adhesion;
        if (solid[j]==0u) { interaction = cfg.cohesion*potential(density(j)); }
        force -= w[k]*potential(rho)*interaction*c;
        momentum += f_in[9u*i+k]*c;
    }
    let u = (momentum+0.5*force)/rho;
    let omega = 1.0/cfg.tau;
    for (var k=0u; k<9u; k++) {
        let c = vec2<f32>(dirs[k]);
        let j = cell(p+dirs[k]);
        let cu = dot(c,u);
        let eq = rho*(1.0+3.0*cu+4.5*cu*cu-1.5*dot(u,u));
        let guo = 3.0*(1.0-0.5*omega)*dot((1.0+3.0*cu)*c-u,force);
        let dest = select(9u*j+k,9u*i+opp[k],solid[j]!=0u);
        f_out[dest] = (1.0-omega)*f_in[9u*i+k]+w[k]*(omega*eq+guo);
    }
}
const ex = vec2<i32>(1,0);
const ey = vec2<i32>(0,1);
fn gradient(p:vec2<i32>) -> vec2<f32> {
    let tl = alpha[cell(p-ex+ey)];
    let tr = alpha[cell(p+ex+ey)];
    let bl = alpha[cell(p-ex-ey)];
    let br = alpha[cell(p+ex-ey)];
    let gx = 4.0*(alpha[cell(p+ex)]-alpha[cell(p-ex)])+(tr-tl)+(br-bl);
    let gy = 4.0*(alpha[cell(p+ey)]-alpha[cell(p-ey)])+(tr-br)+(tl-bl);
    return vec2<f32>(gx,gy)/(12.0*cfg.dx);
}
fn normal(p:vec2<i32>) -> vec2<f32> {
    let g = gradient(p);
    return g/max(length(g),1e-12/cfg.dx);
}
@compute @workgroup_size(8,8,1)
fn vof_csf_step(@builtin(global_invocation_id) id:vec3<u32>) {
    if (any(id.xy>=cfg.size)) { return; }
    let p = vec2<i32>(id.xy);
    let i = cell(p);
    let kappa = -(normal(p+ex).x-normal(p-ex).x+
                  normal(p+ey).y-normal(p-ey).y)/(2.0*cfg.dx);
    let csf = cfg.gamma*kappa*gradient(p);
    let c = cfg.courant;
    let ax = alpha[cell(select(p+ex,p-ex,c.x>=0.0))];
    let ay = alpha[cell(select(p+ey,p-ey,c.y>=0.0))];
    let a = alpha[i]+abs(c.x)*(ax-alpha[i])+abs(c.y)*(ay-alpha[i]);
    vof_out[i] = vec4<f32>(clamp(a,0.0,1.0),kappa,csf);
}
"#;
