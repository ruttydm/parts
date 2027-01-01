//! Round outlet in a horizontal floor. Analytical steady discharge and a
//! separate finite-charge DEM experiment share gravity and grain dimensions.
use super::{ARCHING, Boundary, ContactMaterial, DemWorld, Particle, nonnegative, norm, positive};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HopperSpec {
    pub outlet_mm: f64,
    pub grain_mm: f64,
    pub bulk_density_kg_m3: f64,
    pub grain_density_kg_m3: f64,
    pub gravity_m_s2: f64,
    pub beverloo_c: f64,
    pub beverloo_k: f64,
    /// Critical unconfined yield strength at the flow-function / flow-factor
    /// intersection, measured independently from microscopic adhesion.
    pub critical_strength_pa: f64,
    /// Jenike H(theta) from the outlet geometry chart.
    pub jenike_h: f64,
    pub material: ContactMaterial,
}
impl Default for HopperSpec {
    fn default() -> Self {
        Self {
            outlet_mm: 60.,
            grain_mm: 10.,
            bulk_density_kg_m3: 1550.,
            grain_density_kg_m3: 2600.,
            gravity_m_s2: 9.81,
            beverloo_c: 0.58,
            beverloo_k: 1.5,
            critical_strength_pa: 0.,
            jenike_h: 2.4,
            material: ContactMaterial {
                young_pa: 3e5,
                restitution: 0.32,
                friction: 0.6,
                rolling_friction: 0.12,
                ..Default::default()
            },
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HopperReport {
    pub outlet_mm: f64,
    pub beverloo_kg_s: f64,
    pub critical_outlet_mm: f64,
    pub particles: usize,
    pub discharged: usize,
    pub elapsed_s: f64,
    pub stalled: bool,
    pub spanning_bridge: bool,
    pub diagnostics: Vec<String>,
}

pub fn beverloo_kg_s(h: &HopperSpec) -> f64 {
    let free = ((h.outlet_mm - h.beverloo_k * h.grain_mm) / 1000.).max(0.);
    h.beverloo_c * h.bulk_density_kg_m3 * h.gravity_m_s2.sqrt() * free.powf(2.5)
}
pub fn jenike_diameter_mm(h: &HopperSpec) -> f64 {
    1000. * h.jenike_h * h.critical_strength_pa / (h.gravity_m_s2 * h.bulk_density_kg_m3)
}

// Search the actual contact graph, restricting the path to grains above
// the hole so an annulus of stranded grains cannot count as a bridge.
fn bridge(world: &DemWorld, opening: f64, d: f64, quiet: f64) -> bool {
    let particles = world.particles();
    let near: Vec<_> = particles
        .iter()
        .enumerate()
        .filter_map(|(i, p)| {
            let [x, y, z] = p.position_m;
            (z > -d * 0.5
                && z < 2.5 * d
                && x.hypot(y) < opening + 0.5 * d
                && norm(p.velocity_m_s) < quiet)
                .then_some(i)
        })
        .collect();
    for &start in &near {
        if !world.touching_wall(start, 0) {
            continue;
        }
        let [x, y, _] = particles[start].position_m;
        let mut seen = vec![false; particles.len()];
        let mut stack = vec![start];
        seen[start] = true;
        while let Some(i) = stack.pop() {
            let [u, v, _] = particles[i].position_m;
            if world.touching_wall(i, 0)
                && x * u + y * v < 0.
                && (x - u).hypot(y - v) + d >= 2. * opening
            {
                return true;
            }
            for &j in &near {
                // Only end supports can sit outside the lip. Require a
                // connected path directly over the aperture.
                let [a, b, _] = particles[j].position_m;
                let path_inside = i == start || u.hypot(v) < opening;
                let enters = i != start || a.hypot(b) < opening;
                if path_inside && enters && !seen[j] && world.touching(i, j) {
                    seen[j] = true;
                    stack.push(j);
                }
            }
        }
    }
    false
}

/// A repeatable three-layer charge with a small deterministic perturbation.
/// Stalling requires a quiet, obstructed outlet after five free-fall times
/// without discharge. The contact graph distinguishes arches from plugs.
pub fn analyze_hopper(h: &HopperSpec) -> Result<HopperReport, &'static str> {
    if !positive(&[
        h.grain_mm,
        h.outlet_mm,
        h.bulk_density_kg_m3,
        h.grain_density_kg_m3,
        h.gravity_m_s2,
        h.beverloo_c,
        h.jenike_h,
    ]) || !nonnegative(&[h.beverloo_k, h.critical_strength_pa])
        || h.bulk_density_kg_m3 > h.grain_density_kg_m3
    {
        return Err("#UNIT!");
    }
    let d = h.grain_mm / 1000.;
    let opening = h.outlet_mm / 2000.;
    let mass = PI / 6. * d.powi(3) * h.grain_density_kg_m3;
    let mut grains = Vec::new();
    for layer in 0..3 {
        for row in -3i32..=3 {
            for col in -3..=3 {
                let x = (col as f64 + 0.5 * row.rem_euclid(2) as f64) * 1.01
                    + 0.02 * (layer as f64 + 1.).sin();
                let y = row as f64 * 0.875 + 0.02 * (col as f64 + layer as f64).cos();
                if x.hypot(y) > 2.6 {
                    continue;
                }
                grains.push(Particle::sphere(
                    [x * d, y * d, (0.65 + 1.02 * layer as f64) * d],
                    0.5 * d,
                    mass,
                ));
            }
        }
    }
    let count = grains.len();
    let walls = vec![
        Boundary::Orifice { radius_m: opening },
        Boundary::Cylinder {
            radius_m: (3.15 * d).max(opening + d),
        },
    ];
    let mut world = DemWorld::new(grains, walls, h.material, [0., 0., -h.gravity_m_s2])?;
    let time = (d / h.gravity_m_s2).sqrt();
    let dt = (0.45 * world.timestep_limit_s()).min(time / 60.);
    let steps = (18. * time / dt).ceil() as usize;
    if steps > 50000 || !positive(&[time, dt]) {
        return Err("#TIMESTEP!");
    }
    let mut discharged = 0;
    let mut last_exit = 0;
    let mut elapsed_s = 0.;
    for k in 1..=steps {
        world.step(dt)?;
        elapsed_s = k as f64 * dt;
        let out = world
            .particles()
            .iter()
            .filter(|p| p.position_m[2] < -d)
            .count();
        if out > discharged {
            last_exit = k;
            discharged = out
        }
        if discharged == count {
            break;
        }
    }
    let quiet = 0.08 * d / time;
    let blocked = world.particles().iter().any(|p| {
        let [x, y, z] = p.position_m;
        z > -d && z < 2. * d && x.hypot(y) < opening && norm(p.velocity_m_s) < quiet
    });
    let spanning_bridge = bridge(&world, opening, d, quiet);
    let stalled = discharged < count
        && (steps - last_exit) as f64 * dt > 5. * time
        && (blocked || spanning_bridge);
    let beverloo_kg_s = beverloo_kg_s(h);
    let critical_outlet_mm = jenike_diameter_mm(h);
    if !nonnegative(&[critical_outlet_mm, beverloo_kg_s]) {
        return Err("#UNSTABLE!");
    }
    let mut diagnostics = Vec::new();
    if stalled || h.outlet_mm <= critical_outlet_mm || beverloo_kg_s == 0. {
        diagnostics.push(ARCHING.to_owned())
    }
    if discharged == 0 && diagnostics.is_empty() {
        diagnostics.push("#APPROX!".to_owned())
    }
    Ok(HopperReport {
        outlet_mm: h.outlet_mm,
        beverloo_kg_s,
        critical_outlet_mm,
        particles: count,
        discharged,
        elapsed_s,
        stalled,
        spanning_bridge,
        diagnostics,
    })
}
