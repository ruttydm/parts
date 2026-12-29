#![forbid(unsafe_code)]
use super::featherstone::*;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MotorThermal {
    /// Joint effort per ampere after gearing.
    pub effort_per_amp: f64,
    pub winding_ohm: f64,
    pub thermal_k_per_w: f64,
    pub heat_capacity_j_per_k: f64,
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PidGains {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
}

/// The host can exchange one JSON object and one JSON array per physics step.
/// Callbacks run exactly once per sample, outside the RK4 substages.
pub type StepCallback<'a> = dyn FnMut(&ControllerIpcStep) -> Result<Vec<f64>, String> + 'a;
pub enum ControlMode<'a> {
    PidJoint {
        target: Vec<f64>,
        gains: Vec<PidGains>,
    },
    /// Ideal inner current loop, with effort = Iq * effort_per_amp.
    FocTorque {
        iq_a: Vec<f64>,
    },
    /// Rest-to-rest cubic Hermite interpolation followed by a position hold.
    TrajectorySpline {
        target: Vec<f64>,
        duration_s: f64,
        gains: Vec<PidGains>,
    },
    CustomStepCallback(&'a mut StepCallback<'a>),
}
pub struct ControllerConfig<'a> {
    pub mode: ControlMode<'a>,
    pub initial_q: Vec<f64>,
    pub initial_qd: Vec<f64>,
    pub motors: Vec<MotorThermal>,
    pub ambient_c: f64,
    pub dt_s: f64,
    pub duration_s: f64,
    /// Convex, cyclically ordered vertices in the horizontal support plane z=0.
    pub support_polygon_m: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ControllerIpcStep {
    pub step: usize,
    pub time_s: f64,
    pub dt_s: f64,
    pub q: Vec<f64>,
    pub qd: Vec<f64>,
    pub winding_c: Vec<f64>,
}
impl ControllerIpcStep {
    /// Numeric-only JSON, one LF-terminated message. No runtime codec required.
    pub fn to_json_line(&self) -> Result<String, String> {
        let Self {
            step,
            time_s,
            dt_s,
            q,
            qd,
            winding_c,
        } = self;
        if q.len() != qd.len()
            || q.len() != winding_c.len()
            || !q
                .iter()
                .chain(qd)
                .chain(winding_c)
                .chain([time_s, dt_s])
                .all(|x| x.is_finite())
        {
            return Err("invalid controller state".into());
        }
        Ok(format!(
            r#"{{"step":{step},"time_s":{time_s},"dt_s":{dt_s},"q":{q:?},"qd":{qd:?},"winding_c":{winding_c:?}}}
"#
        ))
    }
    /// Response is a JSON array of joint efforts in moving-link order.
    pub fn parse_effort_line(&self, line: &str) -> Result<Vec<f64>, String> {
        let invalid = "expected a JSON array of finite joint efforts";
        let line = line
            .trim_end_matches(['\n', '\r'])
            .trim_matches([' ', '\t']);
        if line.contains(['\n', '\r']) {
            return Err(invalid.into());
        }
        let body = line
            .strip_prefix('[')
            .and_then(|s| s.strip_suffix(']'))
            .ok_or(invalid)?;
        let mut values = Vec::new();
        for token in body.split(',') {
            let token = token.trim_matches([' ', '\t']);
            let digits = token.strip_prefix('-').unwrap_or(token);
            let integer = digits.split(['.', 'E', 'e']).next().unwrap_or("");
            if integer.is_empty()
                || !integer.bytes().all(|c| c.is_ascii_digit())
                || (integer.len() > 1 && integer.starts_with('0'))
                || digits
                    .split_once('.')
                    .is_some_and(|(_, s)| !s.starts_with(|c: char| c.is_ascii_digit()))
            {
                return Err(invalid.into());
            }
            values.push(
                token
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite())
                    .ok_or(invalid)?,
            );
        }
        if values.len() != self.q.len() {
            return Err(invalid.into());
        }
        Ok(values)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimStepTelemetry {
    /// Pre-integration state, time, and motor temperatures.
    pub state: ControllerIpcStep,
    pub effort: Vec<f64>,
    pub saturated: Vec<bool>,
    pub current_a: Vec<f64>,
    /// Undefined if there is no positive normal reaction.
    pub zmp_m: Option<[f64; 2]>,
    pub tip_margin_m: Option<f64>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClosedLoopSimReport {
    pub steps: Vec<SimStepTelemetry>,
    pub final_state: ControllerIpcStep,
    pub stable: bool,
}

// Signed distance to each supporting line, positive toward the interior.
fn support_edges(poly: &[[f64; 2]]) -> Result<Vec<[f64; 3]>, String> {
    let error = "expected a nondegenerate convex support polygon";
    if poly.len() < 3 || !poly.iter().flatten().all(|x| x.is_finite()) {
        return Err(error.into());
    }
    let pairs = || poly.iter().zip(poly.iter().cycle().skip(1));
    let area: f64 = pairs().map(|(a, b)| a[0] * b[1] - a[1] * b[0]).sum();
    if area == 0. || !area.is_finite() {
        return Err(error.into());
    }
    let mut edges = Vec::new();
    for (a, b) in pairs() {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = dx.hypot(dy);
        if len == 0. {
            return Err(error.into());
        }
        let nx = -dy * area.signum() / len;
        let ny = dx * area.signum() / len;
        let c = nx * a[0] + ny * a[1];
        if poly.iter().any(|[x, y]| nx * x + ny * y < c - 1e-12) {
            return Err(error.into());
        }
        edges.push([nx, ny, c]);
    }
    Ok(edges)
}

fn validate(tree: &ArticulatedTree, c: &ControllerConfig<'_>) -> Result<usize, String> {
    tree.validate()?;
    let n = tree.dof();
    let count = c.duration_s / c.dt_s;
    if n == 0
        || c.initial_q.len() != n
        || c.initial_qd.len() != n
        || c.motors.len() != n
        || !c.ambient_c.is_finite()
        || !c
            .initial_q
            .iter()
            .chain(&c.initial_qd)
            .all(|x| x.is_finite())
        || !(0.001..=0.002).contains(&c.dt_s)
        || !count.is_finite()
        || count < 1.
        || (count - count.round()).abs() > 1e-8
    {
        return Err("invalid initial state or duration (whole 1–2 ms samples required)".into());
    }
    for (k, l) in tree.moving().enumerate() {
        let m = c.motors[k];
        if ![
            m.effort_per_amp,
            m.winding_ohm,
            m.thermal_k_per_w,
            m.heat_capacity_j_per_k,
        ]
        .into_iter()
        .all(|x| x > 0. && x.is_finite())
            || l.limits
                .is_some_and(|[lo, hi]| !(lo..=hi).contains(&c.initial_q[k]))
        {
            return Err(format!("invalid motor or initial travel at {k}"));
        }
    }
    if let ControlMode::TrajectorySpline { duration_s, .. } = &c.mode
        && (!duration_s.is_finite() || *duration_s <= 0.)
    {
        return Err("invalid trajectory duration".into());
    }
    if let ControlMode::PidJoint { target, gains }
    | ControlMode::TrajectorySpline { target, gains, .. } = &c.mode
        && (target.len() != n
            || gains.len() != n
            || !target.iter().all(|x| x.is_finite())
            || gains.iter().any(|g| {
                ![g.kp, g.ki, g.kd]
                    .into_iter()
                    .all(|x| x.is_finite() && x >= 0.)
            }))
    {
        return Err("invalid joint targets or gains".into());
    }
    if let ControlMode::FocTorque { iq_a } = &c.mode
        && iq_a.len() != n
    {
        return Err("invalid current vector".into());
    }
    Ok(count.round() as usize)
}

pub fn run_closed_loop_simulation(
    tree: &ArticulatedTree,
    c: &mut ControllerConfig<'_>,
) -> Result<ClosedLoopSimReport, String> {
    let count = validate(tree, c)?;
    let edges = support_edges(&c.support_polygon_m)?;
    let n = tree.dof();
    let mut integral = vec![0.; n];
    let dt = c.dt_s;
    let mut state = ControllerIpcStep {
        step: 0,
        time_s: 0.,
        dt_s: dt,
        q: c.initial_q.clone(),
        qd: c.initial_qd.clone(),
        winding_c: vec![c.ambient_c; n],
    };
    let mut steps = Vec::new();
    let mut stable = true;
    for step in 0..count {
        let (s, ds) = if let ControlMode::TrajectorySpline { duration_s, .. } = &c.mode {
            let u = (state.time_s / duration_s).min(1.);
            (u * u * (3. - 2. * u), 6. * u * (1. - u) / duration_s)
        } else {
            (1., 0.)
        };
        let mut effort = match &mut c.mode {
            ControlMode::CustomStepCallback(callback) => callback(&state)?,
            ControlMode::FocTorque { iq_a } => iq_a
                .iter()
                .zip(&c.motors)
                .map(|(a, m)| a * m.effort_per_amp)
                .collect(),
            ControlMode::PidJoint { target, gains }
            | ControlMode::TrajectorySpline { target, gains, .. } => {
                let mut out = Vec::new();
                for (i, l) in tree.moving().enumerate() {
                    let delta = target[i] - c.initial_q[i];
                    let error = c.initial_q[i] + s * delta - state.q[i];
                    let g = gains[i];
                    let pd = g.kp * error + g.kd * (ds * delta - state.qd[i]);
                    let trial = integral[i] + dt * error;
                    let raw = pd + g.ki * trial;
                    if raw.abs() <= l.effort_limit || raw * error < 0. {
                        integral[i] = trial;
                    }
                    out.push(raw);
                }
                out
            }
        };
        if effort.len() != n || !effort.iter().all(|t| t.is_finite()) {
            return Err("invalid controller effort vector".into());
        }
        let mut saturated = Vec::new();
        let mut current_a = Vec::new();
        for (i, l) in tree.moving().enumerate() {
            saturated.push(effort[i].abs() > l.effort_limit);
            effort[i] = effort[i].clamp(-l.effort_limit, l.effort_limit);
            current_a.push(effort[i] / c.motors[i].effort_per_amp);
        }
        let acc = aba_forward_dynamics(tree, &state.q, &state.qd, &effort)?;
        let (_, w) = inverse_with_wrench(tree, &state.q, &state.qd, &acc)?;
        let fz = w.linear()[2];
        let zmp_m = (fz > 0.).then(|| [-w.angular()[1] / fz, w.angular()[0] / fz]);
        let tip_margin_m = zmp_m.map(|[x, y]| {
            edges
                .iter()
                .map(|[a, b, d]| a * x + b * y - d)
                .fold(f64::INFINITY, f64::min)
        });
        stable &= tip_margin_m.is_some_and(|v| v >= 0.);
        let mut next = state.clone();
        rk4_step(tree, &mut next.q, &mut next.qd, &effort, dt)?;
        for (i, m) in c.motors.iter().enumerate() {
            // Exact RC solution for constant winding current over this sample.
            let equilibrium =
                c.ambient_c + current_a[i].powi(2) * m.winding_ohm * m.thermal_k_per_w;
            let response = -(-dt / (m.thermal_k_per_w * m.heat_capacity_j_per_k)).exp_m1();
            next.winding_c[i] += (equilibrium - state.winding_c[i]) * response;
            if !next.winding_c[i].is_finite() {
                return Err("non-finite winding temperature".into());
            }
        }
        next.step = step + 1;
        next.time_s = next.step as f64 * dt;
        steps.push(SimStepTelemetry {
            state,
            effort,
            saturated,
            current_a,
            zmp_m,
            tip_margin_m,
        });
        state = next;
    }
    Ok(ClosedLoopSimReport {
        steps,
        final_state: state,
        stable,
    })
}
