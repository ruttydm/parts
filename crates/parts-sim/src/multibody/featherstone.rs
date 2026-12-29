#![forbid(unsafe_code)]
use super::spatial::*;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum JointModel {
    Revolute(Vector3),
    Prismatic(Vector3),
    Fixed,
}
impl JointModel {
    pub fn axis(self) -> Vector3 {
        match self {
            Self::Revolute(a) | Self::Prismatic(a) => a,
            Self::Fixed => [0.; 3],
        }
    }
    fn transform(self, offset: Vector3, q: f64) -> (SpatialTransform, SpatialVec) {
        let zero = [0.; 3];
        match self {
            Self::Revolute(a) => (
                SpatialTransform::new(offset, a, q),
                SpatialVec::new(a, zero),
            ),
            Self::Prismatic(a) => (
                SpatialTransform::new(plus(offset, scale(a, q)), a, 0.),
                SpatialVec::new(zero, a),
            ),
            Self::Fixed => (SpatialTransform::new(offset, zero, 0.), SpatialVec::ZERO),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LinkBody {
    pub name: String,
    /// Parent link index, or None for a joint attached to the world.
    pub parent: Option<usize>,
    /// Joint origin relative to parent. Frames align at q=0.
    pub offset_m: Vector3,
    pub inertia: SpatialInertia,
    pub joint: JointModel,
    /// Travel in radians or metres. RK4 applies inelastic stops after each step.
    pub limits: Option<[f64; 2]>,
    pub damping: f64,
    pub friction: f64,
    /// Symmetric N m or N limit, ignored on fixed links.
    pub effort_limit: f64,
}
impl LinkBody {
    fn resistance(&self, v: f64) -> f64 {
        self.damping * v
            + if v == 0. {
                0.
            } else {
                self.friction * v.signum()
            }
    }
}
/// Parent-before-child storage. State vectors skip fixed bodies.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ArticulatedTree {
    pub links: Vec<LinkBody>,
    pub gravity: Vector3,
}
impl ArticulatedTree {
    pub fn moving(&self) -> impl Iterator<Item = &LinkBody> {
        self.links.iter().filter(|l| l.joint != JointModel::Fixed)
    }
    pub fn dof(&self) -> usize {
        self.moving().count()
    }
    pub fn validate(&self) -> Result<(), String> {
        if self.links.is_empty() || !self.gravity.iter().all(|v| v.is_finite()) {
            return Err("invalid world".into());
        }
        for (i, l) in self.links.iter().enumerate() {
            let a = l.joint.axis();
            let fixed = l.joint == JointModel::Fixed;
            if l.parent.is_some_and(|p| p >= i)
                || !l.inertia.valid()
                || !l.offset_m.iter().all(|x| x.is_finite())
                || (!fixed
                    && (!(dot(a, a) - 1.).abs().is_finite()
                        || (dot(a, a) - 1.).abs() > 1e-10
                        || !l.effort_limit.is_finite()
                        || l.effort_limit <= 0.))
                || ![l.damping, l.friction]
                    .into_iter()
                    .all(|v| v.is_finite() && v >= 0.)
                || l.limits
                    .is_some_and(|[lo, hi]| fixed || !lo.is_finite() || !hi.is_finite() || lo >= hi)
            {
                return Err(format!(
                    "invalid link, inertia, joint or parent at index {i}"
                ));
            }
        }
        Ok(())
    }
}
struct BodyState {
    j: Option<usize>,
    x: SpatialTransform,
    s: SpatialVec,
    v: SpatialVec,
    c: SpatialVec,
    inertia: SpatialMat6,
    bias: SpatialVec,
    a: SpatialVec,
}
fn states(
    tree: &ArticulatedTree,
    q: &[f64],
    qd: &[f64],
    input: &[f64],
) -> Result<Vec<BodyState>, String> {
    tree.validate()?;
    let n = tree.dof();
    if [q, qd, input]
        .iter()
        .any(|a| a.len() != n || !a.iter().all(|x| x.is_finite()))
    {
        return Err("expected one finite state per moving joint".into());
    }
    let mut out: Vec<BodyState> = Vec::with_capacity(tree.links.len());
    let mut index = 0;
    for link in &tree.links {
        let j = (link.joint != JointModel::Fixed).then(|| {
            index += 1;
            index - 1
        });
        let (x, s) = link.joint.transform(link.offset_m, j.map_or(0., |k| q[k]));
        let vj = s * j.map_or(0., |k| qd[k]);
        let v = link.parent.map_or(SpatialVec::ZERO, |p| x.motion(out[p].v)) + vj;
        let inertia = link.inertia.matrix();
        out.push(BodyState {
            j,
            x,
            s,
            v,
            c: v.cross_motion(vj),
            inertia,
            bias: v.cross_force(inertia * v),
            a: SpatialVec::ZERO,
        });
    }
    Ok(out)
}

fn base(tree: &ArticulatedTree) -> SpatialVec {
    SpatialVec::new([0.; 3], scale(tree.gravity, -1.))
}

/// Unclipped actuator effort required for the specified motion, including
/// viscous and Coulomb friction. Also returns support wrench at world origin.
pub fn inverse_with_wrench(
    tree: &ArticulatedTree,
    q: &[f64],
    qd: &[f64],
    qdd: &[f64],
) -> Result<(Vec<f64>, SpatialVec), String> {
    let mut bodies = states(tree, q, qd, qdd)?;
    for (i, link) in tree.links.iter().enumerate() {
        let parent = link.parent.map_or_else(|| base(tree), |p| bodies[p].a);
        let b = &mut bodies[i];
        b.a = b.x.motion(parent) + b.c + b.s * b.j.map_or(0., |k| qdd[k]);
        b.bias = b.bias + b.inertia * b.a;
    }
    let mut tau = vec![0.; q.len()];
    let mut wrench = SpatialVec::ZERO;
    for (i, l) in tree.links.iter().enumerate().rev() {
        let b = &bodies[i];
        if let Some(k) = b.j {
            tau[k] = b.s.dot(b.bias) + l.resistance(qd[k]);
        }
        let f = b.x.force_to_parent(b.bias);
        if let Some(p) = l.parent {
            bodies[p].bias = bodies[p].bias + f;
        } else {
            wrench = wrench + f;
        }
    }
    if !tau.iter().chain(&wrench.0).all(|x| x.is_finite()) {
        return Err("non-finite inverse dynamics".into());
    }
    Ok((tau, wrench))
}
pub fn rnea_inverse_dynamics(
    tree: &ArticulatedTree,
    q: &[f64],
    qd: &[f64],
    qdd: &[f64],
) -> Result<Vec<f64>, String> {
    Ok(inverse_with_wrench(tree, q, qd, qdd)?.0)
}

/// Three linear passes, with a scalar Schur complement per moving joint.
/// Effort limits apply before subtracting friction.
pub fn aba_forward_dynamics(
    tree: &ArticulatedTree,
    q: &[f64],
    qd: &[f64],
    tau: &[f64],
) -> Result<Vec<f64>, String> {
    let mut bodies = states(tree, q, qd, tau)?;
    let mut factors = vec![(SpatialVec::ZERO, 0., 0.); q.len()];
    for (i, l) in tree.links.iter().enumerate().rev() {
        let b = &bodies[i];
        let (ia, pa) = if let Some(k) = b.j {
            let u = b.inertia * b.s;
            let d = b.s.dot(u);
            if !d.is_finite() || d <= 0. {
                return Err(format!("singular joint {k}"));
            }
            let residual = tau[k].clamp(-l.effort_limit, l.effort_limit)
                - l.resistance(qd[k])
                - b.s.dot(b.bias);
            factors[k] = (u, d, residual);
            let reduced = b.inertia.reduced(u, d);
            (reduced, b.bias + reduced * b.c + u * (residual / d))
        } else {
            (b.inertia, b.bias + b.inertia * b.c)
        };
        if let Some(p) = l.parent {
            let x = b.x;
            bodies[p].inertia = bodies[p].inertia + x.inertia_to_parent(ia);
            bodies[p].bias = bodies[p].bias + x.force_to_parent(pa);
        }
    }
    let mut qdd = vec![0.; q.len()];
    for (i, l) in tree.links.iter().enumerate() {
        let parent = l.parent.map_or_else(|| base(tree), |p| bodies[p].a);
        let b = &mut bodies[i];
        b.a = b.x.motion(parent) + b.c;
        if let Some(k) = b.j {
            let (u, d, residual) = factors[k];
            qdd[k] = (residual - u.dot(b.a)) / d;
            if !qdd[k].is_finite() {
                return Err(format!("non-finite acceleration at {k}"));
            }
            b.a = b.a + b.s * qdd[k];
        }
    }
    Ok(qdd)
}

/// Classical RK4 with zero-order hold on motor commands.
pub fn rk4_step(
    tree: &ArticulatedTree,
    q: &mut [f64],
    qd: &mut [f64],
    tau: &[f64],
    dt: f64,
) -> Result<(), String> {
    if !dt.is_finite() || dt <= 0. {
        return Err("invalid step duration".into());
    }
    let a1 = aba_forward_dynamics(tree, q, qd, tau)?;
    let advance = |y: &[f64], k: &[f64], h: f64| -> Vec<f64> {
        y.iter().zip(k).map(|(x, v)| x + h * v).collect()
    };
    let stage = |v: &[f64], a: &[f64], h: f64| -> Result<_, String> {
        let vs = advance(qd, a, h);
        let acc = aba_forward_dynamics(tree, &advance(q, v, h), &vs, tau)?;
        Ok((vs, acc))
    };
    let (v2, a2) = stage(qd, &a1, dt / 2.)?;
    let (v3, a3) = stage(&v2, &a2, dt / 2.)?;
    let (v4, a4) = stage(&v3, &a3, dt)?;
    for (k, l) in tree.moving().enumerate() {
        q[k] += dt / 6. * (qd[k] + 2. * (v2[k] + v3[k]) + v4[k]);
        qd[k] += dt / 6. * (a1[k] + 2. * (a2[k] + a3[k]) + a4[k]);
        if !q[k].is_finite() || !qd[k].is_finite() {
            return Err("RK4 state overflow".into());
        }
        if let Some([lo, hi]) = l.limits {
            if q[k] <= lo {
                q[k] = lo;
                qd[k] = qd[k].max(0.);
            }
            if q[k] >= hi {
                q[k] = hi;
                qd[k] = qd[k].min(0.);
            }
        }
    }
    Ok(())
}
