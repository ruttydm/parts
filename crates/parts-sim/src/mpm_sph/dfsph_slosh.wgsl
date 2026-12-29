// Equal particle mass, M4 kernel. Ratios rho/rho0 cancel the rest density
// in the pressure acceleration. Slice thickness is one metre.
struct Config {
    tank: vec3f, dx: f32,
    gravity: vec3f, dt: f32,
    sound: f32, xsph: f32, slice: u32, project: u32,
    density_pass: u32, rho0: f32,
}
struct Fluid {
    x: vec3f, pad: f32,
    v: vec3f, pad2: f32,
}
@group(0) @binding(0) var<uniform> cfg: Config;
@group(0) @binding(1) var<storage, read> fluid: array<Fluid>;
@group(0) @binding(2) var<storage, read_write> next: array<Fluid>;
@group(0) @binding(3) var<storage, read_write> state: array<vec2f>;
@group(0) @binding(4) var<storage, read_write> coeff: array<f32>;
@group(0) @binding(5) var<storage, read_write> wall_impulse: array<vec4f>;

fn volume() -> f32 {
    return cfg.dx*cfg.dx*select(cfg.dx,1.0,cfg.slice!=0u);
}

// xyz = V grad W, w = V W
fn kernel(r: vec3f) -> vec4f {
    let h = 1.3*cfg.dx;
    let dist = length(r);
    let q = dist/h;
    if q >= 2.0 { return vec4f(0); }
    let a = volume()/(3.14159265*h*h)*select(1.0/h,10.0/7.0,cfg.slice!=0u);
    let b = 2.0-q;
    let w = select(0.25*b*b*b,1.0-1.5*q*q+0.75*q*q*q,q<1.0);
    let dw = select(-0.75*b*b,-3.0*q+2.25*q*q,q<1.0);
    return a*vec4f(r*(dw/(h*max(dist,1e-12*h))),w);
}

@compute @workgroup_size(64)
fn density_pressure(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if i>=arrayLength(&fluid) { return; }
    var rho = 0.0;
    for (var j=0u; j<arrayLength(&fluid); j++) {
        rho += kernel(fluid[i].x-fluid[j].x).w;
    }
    let p = cfg.sound*cfg.sound/7.0*max(pow(rho,7.0)-1.0,0.0)/(rho*rho);
    state[i] = vec2f(rho,p);
}

fn move_particle(i: u32, predicted: vec3f) {
    var x = fluid[i].x;
    var v = predicted;
    let dx = cfg.dx;
    let omega = cfg.sound/dx;
    for (var d=0u; d<3u; d++) {
        if cfg.slice != 0u && d == 1u { v.y=0.0; continue; }
        let gap = min(x[d],cfg.tank[d]-x[d]);
        let dir = select(-1.0,1.0,x[d]<cfg.tank[d]*0.5);
        v[d] += dir*cfg.dt*omega*omega*max(0.5*dx-gap,0.0);
        x[d] += cfg.dt*v[d];
        if x[d]<0.25*dx { x[d]=0.25*dx; v[d]=max(0.0,v[d]); }
        if x[d]>cfg.tank[d]-0.25*dx {
            x[d]=cfg.tank[d]-0.25*dx;
            v[d]=min(0.0,v[d]);
        }
    }
    wall_impulse[i] = vec4f((predicted-v)*(cfg.rho0*volume()),0.0);
    next[i] = Fluid(x,0.0,v,0.0);
}

@compute @workgroup_size(64)
fn force_integrate(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if i>=arrayLength(&fluid) { return; }
    var v = fluid[i].v + cfg.dt*cfg.gravity;
    for (var j=0u; j<arrayLength(&fluid); j++) {
        let w = kernel(fluid[i].x-fluid[j].x);
        let pair = state[i]+state[j];
        v -= cfg.dt*pair.y*w.xyz;
        v += (2.0*cfg.xsph*w.w/pair.x)*(fluid[j].v-fluid[i].v);
    }
    if cfg.slice!=0u { v.y=0.0; }
    if cfg.project==0u { move_particle(i,v); }
    else { next[i]=Fluid(fluid[i].x,0.0,v,0.0); }
}

@compute @workgroup_size(64)
fn projection_coeff(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if i>=arrayLength(&fluid) { return; }
    var center = vec3f(0);
    var diag = 0.0;
    var rate = 0.0;
    for (var j=0u; j<arrayLength(&fluid); j++) {
        let grad = kernel(fluid[i].x-fluid[j].x).xyz;
        center += grad;
        diag += dot(grad,grad);
        rate += dot(grad,next[i].v-next[j].v);
    }
    diag += dot(center,center);
    coeff[i] = 0.0;
    if cfg.density_pass!=0u { rate += (state[i].x-1.0)/cfg.dt; }
    else if state[i].x<=0.95 { return; }
    if diag>1e-12 { coeff[i]=0.4*max(rate,0.0)/diag; }
}

@compute @workgroup_size(64)
fn projection_apply(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if i>=arrayLength(&fluid) { return; }
    var v = next[i].v;
    for (var j=0u; j<arrayLength(&fluid); j++) {
        v -= (coeff[i]+coeff[j])*kernel(fluid[i].x-fluid[j].x).xyz;
    }
    next[i].v = v;
}

@compute @workgroup_size(64)
fn advect(@builtin(global_invocation_id) id: vec3u) {
    if id.x>=arrayLength(&fluid) { return; }
    move_particle(id.x,next[id.x].v);
}
