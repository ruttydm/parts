// Positions in metres. Grid origin includes halo. Contact planes in world coordinates.
struct Config {
    dims: vec3u, external_stress: u32,
    origin: vec3f, h: f32,
    gravity: vec3f, dt: f32,
    mu: f32, lambda: f32, wall_half: f32, sticky: u32,
    hopper_z: f32, outlet_radius: f32, // hopper_z <= 0 disables the plate
}
struct Particle {
    x: vec3f, mass: f32,
    v: vec3f, volume: f32,
    c: mat3x3f, f: mat3x3f, tau: mat3x3f,
}
@group(0) @binding(0) var<uniform> cfg: Config;
@group(0) @binding(1) var<storage, read_write> particles: array<Particle>;
@group(0) @binding(2) var<storage, read_write> grid: array<vec4f>;
@group(0) @binding(3) var<storage, read_write> fault: atomic<u32>;

const I = mat3x3f(vec3f(1,0,0),vec3f(0,1,0),vec3f(0,0,1));

fn node_position(i: u32) -> vec3f {
    let n = cfg.dims;
    let coord = vec3u(i % n.x, (i / n.x) % n.y, i / (n.x*n.y));
    return cfg.origin + cfg.h * vec3f(coord);
}

fn weight(delta: vec3f) -> f32 {
    let r = abs(delta) / cfg.h;
    let edge = max(vec3f(0), vec3f(1.5)-r);
    let w = select(0.5*edge*edge, vec3f(0.75)-r*r, r < vec3f(0.5));
    return w.x*w.y*w.z;
}

// Gather per node to avoid racing, non-portable float atomics.
@compute @workgroup_size(64)
fn p2g(@builtin(global_invocation_id) id: vec3u) {
    if id.x >= arrayLength(&grid) { return; }
    let x = node_position(id.x);
    var total = vec4f(0);
    for (var j=0u; j<arrayLength(&particles); j++) {
        let p = particles[j];
        let r = x-p.x;
        let w = weight(r);
        if w == 0.0 { continue; }
        var tau = p.tau;
        if cfg.external_stress == 0u {
            let jac = determinant(p.f);
            if !(jac > 0.0) { atomicOr(&fault,1u); return; }
            tau = cfg.mu*(p.f*transpose(p.f)-I) + (cfg.lambda*log(jac))*I;
        }
        let a = p.mass*p.c - (4.0*cfg.dt*p.volume/(cfg.h*cfg.h))*tau;
        total += w*vec4f(p.mass*p.v+a*r,p.mass);
    }
    grid[id.x] = total;
}

@compute @workgroup_size(64)
fn grid_op(@builtin(global_invocation_id) id: vec3u) {
    if id.x >= arrayLength(&grid) { return; }
    let g = grid[id.x];
    if g.w <= 0.0 { return; }
    let x = node_position(id.x);
    var v = g.xyz/g.w + cfg.dt*cfg.gravity;
    let dz = cfg.hopper_z - x.z;
    let plate = cfg.hopper_z > 0.0 && dz >= 0.0 && dz < 2.0*cfg.h && length(x.xy) >= cfg.outlet_radius;
    if x.z <= 0.0 || plate {
        v.z = max(0.0,v.z);
        if cfg.sticky != 0u { v=vec3f(0); }
    }
    for (var d=0u; d<2u; d++) {
        if cfg.wall_half > 0.0 && abs(x[d]) >= cfg.wall_half {
            if x[d]*v[d] > 0.0 { v[d]=0.0; }
            if cfg.sticky != 0u { v=vec3f(0); }
        }
    }
    grid[id.x] = vec4f(v,g.w);
}

@compute @workgroup_size(64)
fn g2p(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    if i >= arrayLength(&particles) { return; }
    let p = particles[i];
    let base = vec3i(floor((p.x-cfg.origin)/cfg.h-vec3f(0.5)));
    if any(base < vec3i(0)) || any(base+vec3i(2) >= vec3i(cfg.dims)) {
        atomicOr(&fault,2u);
        return;
    }
    var v = vec3f(0);
    var c = mat3x3f();
    for (var j=0u; j<27u; j++) {
        let b = vec3u(base)+vec3u(j%3u,(j/3u)%3u,j/9u);
        let k = b.x + cfg.dims.x*(b.y+cfg.dims.y*b.z);
        let r = node_position(k)-p.x;
        let wv = weight(r)*grid[k].xyz;
        v += wv;
        c += (4.0/(cfg.h*cfg.h))*mat3x3f(wv*r.x,wv*r.y,wv*r.z);
    }
    let f = (I+cfg.dt*c)*p.f;
    if !(determinant(f)>0.0) { atomicOr(&fault,1u); return; }
    particles[i].v = v;
    particles[i].x = p.x + cfg.dt*v;
    particles[i].c = c;
    particles[i].f = f;
}
