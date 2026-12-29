//! Dispatch update_h then update_e in separate dispatches. Nodes, materials,
//! impressed currents and zero-initialized memory use x-fastest (cells + 1)
//! storage. Profiles concatenate the x, y and z node arrays. Profile.xyz is
//! (1/(kappa*d), b, a/d), using the matched electric and magnetic profiles.
//! Material.xyz fields are the per-edge trapezoidal decay and dt/(eps+sigma*dt/2).
//! Both coefficients must be zero on tangential PEC and unused padding edges.
pub const MAXWELL_FDTD_WGSL: &str = r#"
struct Grid {
    cells: vec3<u32>,
    dt_over_mu: f32,
}
struct Medium {
    decay: vec4<f32>,
    scale: vec4<f32>,
    current: vec4<f32>,
}
struct Memory {
    positive: vec4<f32>,
    negative: vec4<f32>,
}
struct Profile {
    electric: vec4<f32>,
    magnetic: vec4<f32>,
}
@group(0) @binding(0) var<uniform> grid: Grid;
@group(0) @binding(1) var<storage, read_write> e: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read_write> h: array<vec4<f32>>;
@group(0) @binding(3) var<storage, read> materials: array<Medium>;
@group(0) @binding(4) var<storage, read_write> psi_h: array<Memory>;
@group(0) @binding(5) var<storage, read_write> psi_e: array<Memory>;
@group(0) @binding(6) var<storage, read> profiles: array<Profile>;

struct Curl {
    value: vec3<f32>,
    memory: Memory,
}
fn stretched(dx: vec3<f32>, dy: vec3<f32>, dz: vec3<f32>,
             px: vec4<f32>, py: vec4<f32>, pz: vec4<f32>, old: Memory) -> Curl {
    let inv = vec3<f32>(px.x, py.x, pz.x);
    let b = vec3<f32>(px.y, py.y, pz.y);
    let a = vec3<f32>(px.z, py.z, pz.z);
    let pos = vec3<f32>(dy.z, dz.x, dx.y);
    let neg = vec3<f32>(dz.y, dx.z, dy.x);
    let mp = b.yzx * old.positive.xyz + a.yzx * pos;
    let mn = b.zxy * old.negative.xyz + a.zxy * neg;
    let mem = Memory(vec4<f32>(mp, 0.0), vec4<f32>(mn, 0.0));
    return Curl(pos * inv.yzx + mp - neg * inv.zxy - mn, mem);
}

@compute @workgroup_size(4,4,4)
fn update_h(@builtin(global_invocation_id) p: vec3<u32>) {
    if any(p >= grid.cells) { return; }
    let sy = grid.cells.x + 1u;
    let sz = sy * (grid.cells.y + 1u);
    let i = p.x + sy * p.y + sz * p.z;
    let v = e[i].xyz;
    let curl = stretched(e[i+1u].xyz - v, e[i+sy].xyz - v, e[i+sz].xyz - v,
        profiles[p.x].magnetic, profiles[sy+p.y].magnetic,
        profiles[sy+grid.cells.y+1u+p.z].magnetic, psi_h[i]);
    psi_h[i] = curl.memory;
    h[i] = vec4<f32>(h[i].xyz - grid.dt_over_mu * curl.value, 0.0);
}

@compute @workgroup_size(4,4,4)
fn update_e(@builtin(global_invocation_id) p: vec3<u32>) {
    if any(p > grid.cells) { return; }
    let sy = grid.cells.x + 1u;
    let sz = sy * (grid.cells.y + 1u);
    let i = p.x + sy * p.y + sz * p.z;
    let v = h[i].xyz;
    let curl = stretched(v - h[i-min(i,1u)].xyz, v - h[i-min(i,sy)].xyz,
        v - h[i-min(i,sz)].xyz, profiles[p.x].electric, profiles[sy+p.y].electric,
        profiles[sy+grid.cells.y+1u+p.z].electric, psi_e[i]);
    psi_e[i] = curl.memory;
    let mat = materials[i];
    e[i] = vec4<f32>(mat.decay.xyz * e[i].xyz + mat.scale.xyz *
        (curl.value - mat.current.xyz), 0.0);
}
"#;
