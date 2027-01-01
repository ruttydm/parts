use super::contact::{Contact, History, Wrench};
use super::{ContactMaterial, V, add, cross, dot, mul, nonnegative, norm, positive, sub};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Particle {
    pub position_m: V,
    pub velocity_m_s: V,
    pub spin_rad_s: V,
    /// Unit quaternion, scalar first.
    pub orientation: [f64; 4],
    pub mass_kg: f64,
    pub radius_m: f64,
}
impl Particle {
    pub fn sphere(position_m: V, radius_m: f64, mass_kg: f64) -> Self {
        Self {
            position_m,
            radius_m,
            mass_kg,
            velocity_m_s: [0.; 3],
            spin_rad_s: [0.; 3],
            orientation: [1., 0., 0., 0.],
        }
    }
    pub fn inertia(&self) -> f64 {
        0.4 * self.mass_kg * self.radius_m.powi(2)
    }
    fn valid(&self) -> bool {
        positive(&[self.radius_m, self.mass_kg, self.inertia()])
            && self
                .position_m
                .iter()
                .chain(&self.velocity_m_s)
                .chain(&self.spin_rad_s)
                .all(|x| x.is_finite())
            && (self.orientation.iter().map(|x| x * x).sum::<f64>() - 1.).abs() < 1e-6
    }
    fn kick(&mut self, w: Wrench, dt: f64) {
        self.velocity_m_s = add(self.velocity_m_s, mul(w.force, dt / self.mass_kg));
        self.spin_rad_s = add(self.spin_rad_s, mul(w.torque, dt / self.inertia()));
    }
    fn drift(&mut self, dt: f64) {
        self.position_m = add(self.position_m, mul(self.velocity_m_s, dt));
        let speed = norm(self.spin_rad_s);
        if speed == 0. {
            return;
        }
        let (sin, cos) = (0.5 * dt * speed).sin_cos();
        let axis = mul(self.spin_rad_s, sin / speed);
        let [w, x, y, z] = self.orientation;
        let v = [x, y, z];
        let [x, y, z] = add(add(mul(v, cos), mul(axis, w)), cross(axis, v));
        let q = [cos * w - dot(axis, v), x, y, z];
        let len = q.iter().map(|x| x * x).sum::<f64>().sqrt();
        self.orientation = q.map(|x| x / len);
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Boundary {
    /// Half-space dot(position, unit_normal) >= offset_m.
    Plane { unit_normal: V, offset_m: f64 },
    /// Inside an upright cylinder, centred on the Z axis.
    Cylinder { radius_m: f64 },
    /// Top of a half-space with a through bore, including the circular lip.
    Orifice { radius_m: f64 },
}
impl Boundary {
    fn valid(self) -> bool {
        match self {
            Self::Plane {
                unit_normal,
                offset_m,
            } => offset_m.is_finite() && (norm(unit_normal) - 1.).abs() < 1e-10,
            Self::Cylinder { radius_m } => positive(&[radius_m]),
            Self::Orifice { radius_m } => nonnegative(&[radius_m]),
        }
    }
    fn distance(self, p: V) -> (V, f64) {
        let [x, y, z] = p;
        let r = x.hypot(y);
        let inward = if r > 0. {
            [-x / r, -y / r, 0.]
        } else {
            [1., 0., 0.]
        };
        match self {
            Self::Plane {
                unit_normal,
                offset_m,
            } => (unit_normal, dot(p, unit_normal) - offset_m),
            Self::Cylinder { radius_m } => (inward, radius_m - r),
            Self::Orifice { radius_m } => {
                let gap = radius_m - r;
                if z <= 0. && gap > z {
                    (inward, gap)
                } else if gap <= 0. {
                    ([0., 0., 1.], z)
                } else {
                    let d = z.hypot(gap);
                    (add(mul(inward, gap / d), [0., 0., z / d]), d)
                }
            }
        }
    }
}

/// Fixed topology preserves contact identities. Hash iteration order is
/// irrelevant: the force reduction always follows particle and stencil order.
pub struct DemWorld {
    particles: Vec<Particle>,
    walls: Vec<Boundary>,
    material: ContactMaterial,
    gravity: V,
    cell_size: f64,
    max_step: f64,
    loads: Vec<Wrench>,
    history: HashMap<(usize, usize), History>,
    grid: HashMap<[i64; 3], usize>,
    next: Vec<Option<usize>>,
}
impl DemWorld {
    pub fn new(
        particles: Vec<Particle>,
        walls: Vec<Boundary>,
        material: ContactMaterial,
        gravity_m_s2: V,
    ) -> Result<Self, &'static str> {
        if !material.valid()
            || particles.is_empty()
            || particles.iter().any(|p| !p.valid())
            || walls.iter().any(|w| !w.valid())
            || gravity_m_s2.iter().any(|x| !x.is_finite())
        {
            return Err("#UNIT!");
        }
        let max_step = 0.2
            * particles
                .iter()
                .map(|p| material.rayleigh_time_s(p))
                .fold(f64::INFINITY, f64::min);
        let r = particles.iter().map(|p| p.radius_m).fold(0., f64::max);
        let cell_size = 2. * r + material.range(r);
        if !positive(&[max_step, cell_size]) {
            return Err("#UNIT!");
        }
        let count = particles.len();
        let mut world = Self {
            particles,
            walls,
            material,
            gravity: gravity_m_s2,
            cell_size,
            max_step,
            loads: vec![Wrench::default(); count],
            history: HashMap::new(),
            grid: HashMap::with_capacity(count),
            next: vec![None; count],
        };
        world.evaluate(0.);
        Ok(world)
    }
    pub fn particles(&self) -> &[Particle] {
        &self.particles
    }
    pub fn force_n(&self, i: usize) -> V {
        self.loads[i].force
    }
    pub fn torque_nm(&self, i: usize) -> V {
        self.loads[i].torque
    }
    /// Strict upper bound, 20% of the shortest Rayleigh time.
    pub fn timestep_limit_s(&self) -> f64 {
        self.max_step
    }
    pub fn touching(&self, i: usize, j: usize) -> bool {
        self.history.contains_key(&(i.min(j), i.max(j)))
    }
    pub fn touching_wall(&self, i: usize, wall: usize) -> bool {
        self.history.contains_key(&(i, self.particles.len() + wall))
    }

    /// Velocity Verlet with velocity-dependent forces evaluated at half step.
    pub fn step(&mut self, dt_s: f64) -> Result<(), &'static str> {
        if !(dt_s > 0. && dt_s < self.max_step) {
            return Err("#TIMESTEP!");
        }
        for (p, w) in self.particles.iter_mut().zip(&self.loads) {
            p.kick(*w, dt_s / 2.);
            p.drift(dt_s);
        }
        self.evaluate(dt_s);
        for (p, w) in self.particles.iter_mut().zip(&self.loads) {
            p.kick(*w, dt_s / 2.);
            if !p.valid() {
                return Err("#UNSTABLE!");
            }
        }
        Ok(())
    }

    fn evaluate(&mut self, dt: f64) {
        let count = self.particles.len();
        let mut active = HashMap::with_capacity(self.history.len());
        self.grid.clear();
        for (i, p) in self.particles.iter().enumerate() {
            self.loads[i] = Wrench {
                force: mul(self.gravity, p.mass_kg),
                torque: [0.; 3],
            };
            let cell = p.position_m.map(|x| (x / self.cell_size).floor() as i64);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let key = [
                            cell[0].wrapping_add(dx),
                            cell[1].wrapping_add(dy),
                            cell[2].wrapping_add(dz),
                        ];
                        let mut head = self.grid.get(&key).copied();
                        while let Some(j) = head {
                            head = self.next[j];
                            let q = &self.particles[j];
                            let d = sub(q.position_m, p.position_m);
                            let r = q.radius_m + p.radius_m;
                            let d2 = dot(d, d);
                            if d2 >= r * r && self.material.gamma_j_m2 == 0. {
                                continue;
                            }
                            let len = d2.sqrt();
                            let n = if len > 0. {
                                mul(d, len.recip())
                            } else {
                                [1., 0., 0.]
                            };
                            let c = Contact {
                                n,
                                delta: r - len,
                                dt,
                                old: self.history.get(&(j, i)).copied(),
                            };
                            if let Some((a, b, h)) = self.material.resolve(q, Some(p), c) {
                                self.loads[j].accumulate(a);
                                self.loads[i].accumulate(b);
                                active.insert((j, i), h);
                            }
                        }
                    }
                }
            }
            self.next[i] = self.grid.insert(cell, i);
            for (k, wall) in self.walls.iter().enumerate() {
                let (n, d) = wall.distance(p.position_m);
                let key = (i, count + k);
                let c = Contact {
                    n,
                    delta: p.radius_m - d,
                    dt,
                    old: self.history.get(&key).copied(),
                };
                if let Some((a, _, h)) = self.material.resolve(p, None, c) {
                    self.loads[i].accumulate(a);
                    active.insert(key, h);
                }
            }
        }
        self.history = active;
    }
}

impl Wrench {
    fn accumulate(&mut self, w: Self) {
        self.force = add(self.force, w.force);
        self.torque = add(self.torque, w.torque);
    }
}
