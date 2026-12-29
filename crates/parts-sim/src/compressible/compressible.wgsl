struct Params {
    cells: u32,
    nodes: u32,  // 2 or 3 per cell
    gamma: f32,
    dt_over_dx: f32,
    alpha: f32,
}
@group(0) @binding(0) var<uniform> cfg: Params;
@group(0) @binding(1) var<storage, read> base_state: array<vec4f>;
@group(0) @binding(2) var<storage, read> stage: array<vec4f>;
@group(0) @binding(3) var<storage, read> ghosts: array<vec4f>;
@group(0) @binding(4) var<storage, read_write> faces: array<vec4f>;
@group(0) @binding(5) var<storage, read_write> result_state: array<vec4f>;
@group(0) @binding(6) var<storage, read> area: array<f32>;
@group(0) @binding(7) var<storage, read_write> rejected: atomic<u32>;

fn pressure(q: vec4f) -> f32 {
    return (cfg.gamma - 1.0) * (q.w - 0.5 * dot(q.yz, q.yz) / q.x);
}
fn flux(q: vec4f) -> vec4f {
    let u = q.y / q.x;
    let p = pressure(q);
    return u * q + vec4f(0.0, p, 0.0, p*u);
}
fn hllc(l: vec4f, r: vec4f) -> vec4f {
    let ul = l.y / l.x;
    let ur = r.y / r.x;
    let pl = pressure(l);
    let pr = pressure(r);
    let al = sqrt(cfg.gamma * pl / l.x);
    let ar = sqrt(cfg.gamma * pr / r.x);
    let pv = max(0.0, 0.5*(pl+pr) - 0.125*(ur-ul)*(l.x+r.x)*(al+ar));
    let k = (cfg.gamma+1.0)/(2.0*cfg.gamma);
    let sl = ul - al * sqrt(1.0+k*max(0.0,pv/pl-1.0));
    let sr = ur + ar * sqrt(1.0+k*max(0.0,pv/pr-1.0));
    if sl >= 0.0 && ur >= ar { return flux(l); }
    if sr <= 0.0 && ul <= -al { return flux(r); }
    let dl = l.x*(sl-ul);
    let dr = r.x*(sr-ur);
    let sm = (pr-pl+dl*ul-dr*ur)/(dl-dr);
    let ps = pl+dl*(sm-ul);
    if ps > 0.0 && sl < sm && sm < sr {
        if sl >= 0.0 { return flux(l); }
        if sr <= 0.0 { return flux(r); }
        let q = select(r,l,sm>=0.0);
        let s = select(sr,sl,sm>=0.0);
        let u = q.y/q.x;
        let rho = q.x*(s-u)/(s-sm);
        let star = vec4f(rho, rho*sm, rho*q.z/q.x,
            ((s-u)*q.w-pressure(q)*u+ps*sm)/(s-sm));
        if rho > 0.0 && pressure(star) > 0.0 {
            return flux(q)+s*(star-q);
        }
    }
    let a = min(0.0,min(sl,ur-ar));
    let b = max(0.0,max(sr,ul+al));
    return (b*flux(l)-a*flux(r)+a*b*(r-l))/(b-a);
}

@compute @workgroup_size(64)
fn compute_hllc_fluxes(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if i > cfg.cells { return; }
    var l = ghosts[0];
    var r = ghosts[1];
    if i > 0u { l = stage[i*cfg.nodes-1u]; }
    if i < cfg.cells { r = stage[i*cfg.nodes]; }
    faces[i] = hllc(l,r);
}

@compute @workgroup_size(64)
fn rk_update_state(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    let n = cfg.nodes;
    if i >= n*cfg.cells { return; }
    let cell = i/n;
    let j = i%n;
    let q = stage[i];
    var d = vec3f(-0.5,0.5,0.0);
    var lift = 1.0;
    if n == 3u {
        lift = 3.0;
        d = vec3f(-0.5,0.0,0.5);
        if j == 0u { d = vec3f(-1.5,2.0,-0.5); }
        if j == 2u { d = vec3f(0.5,-2.0,1.5); }
    }
    var rhs = vec4f(0.0);
    for (var k = 0u; k < n; k++) {
        let idx = cell*n+k;
        rhs += d[k]*area[idx]*(vec4f(0.0,pressure(q),0.0,0.0)-flux(stage[idx]));
    }
    if j == 0u { rhs += lift*area[i]*(faces[cell]-flux(q)); }
    if j+1u == n { rhs -= lift*area[i]*(faces[cell+1u]-flux(q)); }
    let updated = mix(base_state[i],q+(2.0*cfg.dt_over_dx/area[i])*rhs,cfg.alpha);
    if !(updated.x > 0.0 && pressure(updated) > 0.0 && all(abs(updated) < vec4f(3.4e38))) {
        atomicStore(&rejected,1u);
    }
    result_state[i] = updated;
}
