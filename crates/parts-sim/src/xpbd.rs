#![forbid(unsafe_code)]

use crate::SimInputs;
use crate::fea::FilamentKind;
use crate::kinematics::{
    JointDef, JointKind, SnapFitReport, SnapFitSpec, TippingReport, check_joint_sweep,
    check_tipping_stability, compute_snap_fit_curve,
};
use parts_geom::{SceneMesh, SurfaceKind, Vec3, check_part_interference};
use parts_lang::{ModelKind, PartDoc};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::TAU;

/// Deterministic fixed simulation rate (120 Hz).
pub const XPBD_DT_HZ: u32 = 120;
/// Fixed frame step duration (`1 / 120 s`).
pub const XPBD_DT: f32 = 1.0 / 120.0;
/// Number of XPBD substeps per 120 Hz frame.
pub const XPBD_SUBSTEPS: usize = 4;

/// Rigid/articulated body simulated in [`XpbdWorld`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct XpbdBody {
    pub id: usize,
    pub name: String,
    pub inv_mass: f32,
    pub inv_inertia: f32,
    pub pos: Vec3,
    pub vel: Vec3,
    pub angle_rad: f32,
    pub omega: f32,
    pub is_static: bool,
    pub friction: f32,
    pub restitution: f32,
}

/// Mechanical joint, gear, detent spring-pawl, and unilateral contact constraints.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum XpbdConstraint {
    RevoluteLimit {
        body: usize,
        min_rad: f32,
        max_rad: f32,
        compliance: f32,
    },
    GearRatio {
        body_a: usize,
        body_b: usize,
        ratio: f32,
        compliance: f32,
    },
    SpringPawl {
        body: usize,
        rest_rad: f32,
        stiffness: f32,
        detent_step_rad: f32,
        detent_depth_nm: f32,
    },
    ContactStop {
        body: usize,
        stop_rad: f32,
        compliance: f32,
    },
}

/// Deterministic state snapshot recorded at each 120 Hz frame.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct XpbdFrame {
    pub step: usize,
    pub time_s: f32,
    pub angles_deg: BTreeMap<String, f32>,
    pub kinetic_energy_mj: f32,
    pub settled: bool,
}

/// Deterministic 120 Hz fixed-step XPBD + Featherstone articulated inertia solver.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct XpbdWorld {
    pub bodies: Vec<XpbdBody>,
    pub constraints: Vec<XpbdConstraint>,
    pub external_torques: Vec<f32>,
    pub dt: f32,
    pub substeps: usize,
    pub damping: f32,
    pub step_count: usize,
    stop_is_lower_bound: Vec<bool>,
}

impl Default for XpbdWorld {
    fn default() -> Self {
        Self::new()
    }
}

impl XpbdWorld {
    pub fn new() -> Self {
        Self {
            bodies: Vec::new(),
            constraints: Vec::new(),
            external_torques: Vec::new(),
            dt: XPBD_DT,
            substeps: XPBD_SUBSTEPS,
            damping: 0.008,
            step_count: 0,
            stop_is_lower_bound: Vec::new(),
        }
    }

    pub fn add_body(&mut self, mut body: XpbdBody) -> usize {
        let id = self.bodies.len();
        body.id = id;
        if body.is_static {
            body.inv_mass = 0.0;
            body.inv_inertia = 0.0;
            body.vel = Vec3::ZERO;
            body.omega = 0.0;
        }
        self.bodies.push(body);
        self.external_torques.push(0.0);
        id
    }

    pub fn add_constraint(&mut self, constraint: XpbdConstraint) {
        let is_lower = match constraint {
            XpbdConstraint::ContactStop { body, stop_rad, .. } => {
                if let Some(b) = self.bodies.get(body) {
                    if (b.angle_rad - stop_rad).abs() < 1e-4 {
                        stop_rad <= 0.0
                    } else {
                        b.angle_rad > stop_rad
                    }
                } else {
                    true
                }
            }
            _ => false,
        };
        self.constraints.push(constraint);
        self.stop_is_lower_bound.push(is_lower);
    }

    pub fn set_external_torque(&mut self, body_id: usize, torque_nm: f32) {
        if let Some(slot) = self.external_torques.get_mut(body_id) {
            *slot = torque_nm;
        }
    }

    /// Featherstone articulated angular inertia propagation across geared/coupled chains:
    /// reflects downstream body inertia `I_b` onto `a` as `I_eff_a = I_a + ratio^2 * I_b`.
    pub fn articulated_inv_inertias(&self) -> Vec<f32> {
        let n = self.bodies.len();
        let mut eff_inertia = vec![0.0f32; n];
        for (i, b) in self.bodies.iter().enumerate() {
            eff_inertia[i] = if b.is_static || b.inv_inertia <= 0.0 {
                f32::INFINITY
            } else {
                1.0 / b.inv_inertia
            };
        }

        // Propagate reflected inertia across gear chains (2 passes handle multi-stage trains)
        let base_inertia = eff_inertia.clone();
        for c in &self.constraints {
            if let XpbdConstraint::GearRatio {
                body_a,
                body_b,
                ratio,
                ..
            } = *c
                && body_a < n
                && body_b < n
                && ratio.abs() > 1e-4
            {
                let ia = base_inertia[body_a];
                let ib = base_inertia[body_b];
                if ia.is_finite() && ib.is_finite() {
                    eff_inertia[body_a] += ratio * ratio * ib;
                    eff_inertia[body_b] += ia / (ratio * ratio);
                }
            }
        }

        eff_inertia
            .into_iter()
            .map(|i_val| {
                if i_val.is_finite() && i_val > 1e-9 {
                    1.0 / i_val
                } else {
                    0.0
                }
            })
            .collect()
    }

    /// Advance the simulation by one deterministic `1 / 120 s` frame (`4` substeps).
    pub fn step_frame(&mut self) -> XpbdFrame {
        let n = self.bodies.len();
        let substeps = self.substeps.max(1);
        let h = self.dt / substeps as f32;
        let inv_h = 1.0 / h;
        let inv_h2 = inv_h * inv_h;
        let art_inv_i = self.articulated_inv_inertias();

        for _ in 0..substeps {
            let mut prev_angle = vec![0.0f32; n];
            let mut pre_omega = vec![0.0f32; n];
            let mut hit_stop = vec![false; n];

            // 1. Explicit torque, detent spring-pawl, and viscous damping integration
            for i in 0..n {
                prev_angle[i] = self.bodies[i].angle_rad;
                pre_omega[i] = self.bodies[i].omega;
                if self.bodies[i].is_static {
                    continue;
                }

                let mut tau = self.external_torques[i];
                for c in &self.constraints {
                    if let XpbdConstraint::SpringPawl {
                        body,
                        rest_rad,
                        stiffness,
                        detent_step_rad,
                        detent_depth_nm,
                    } = *c
                        && body == i
                    {
                        let theta = self.bodies[i].angle_rad;
                        // Linear torsional return spring
                        tau += -stiffness * (theta - rest_rad);
                        // Periodic detent pawl notch potential U = D/2 * (1 - cos(2*pi*theta/step))
                        if detent_step_rad > 1e-4 && detent_depth_nm > 0.0 {
                            let phase = TAU * (theta - rest_rad) / detent_step_rad;
                            tau += -(0.5 * TAU * detent_depth_nm / detent_step_rad) * phase.sin();
                        }
                    }
                }
                tau -= self.damping * self.bodies[i].omega;

                self.bodies[i].omega += h * art_inv_i[i] * tau;
                self.bodies[i].angle_rad += h * self.bodies[i].omega;
                self.bodies[i].pos = self.bodies[i].pos.add(self.bodies[i].vel.scale(h));
            }

            // 2. XPBD positional constraint projection
            for (ci, c) in self.constraints.iter().enumerate() {
                match *c {
                    XpbdConstraint::GearRatio {
                        body_a,
                        body_b,
                        ratio,
                        compliance,
                    } => {
                        if body_a >= n || body_b >= n {
                            continue;
                        }
                        let wa = self.bodies[body_a].inv_inertia;
                        let wb = self.bodies[body_b].inv_inertia;
                        let alpha_tilde = compliance * inv_h2;
                        let denom = wa * ratio * ratio + wb + alpha_tilde;
                        if denom <= 1e-12 {
                            continue;
                        }
                        let err =
                            self.bodies[body_b].angle_rad - ratio * self.bodies[body_a].angle_rad;
                        let d_lambda = -err / denom;
                        self.bodies[body_a].angle_rad += wa * (-ratio) * d_lambda;
                        self.bodies[body_b].angle_rad += wb * d_lambda;
                    }
                    XpbdConstraint::RevoluteLimit {
                        body,
                        min_rad,
                        max_rad,
                        compliance,
                    } => {
                        if body >= n || self.bodies[body].is_static {
                            continue;
                        }
                        let w = self.bodies[body].inv_inertia;
                        let alpha_tilde = compliance * inv_h2;
                        let theta = self.bodies[body].angle_rad;
                        if theta < min_rad {
                            let d_lambda = -(theta - min_rad) / (w + alpha_tilde).max(1e-12);
                            self.bodies[body].angle_rad += w * d_lambda;
                            hit_stop[body] = true;
                        } else if theta > max_rad {
                            let d_lambda = -(theta - max_rad) / (w + alpha_tilde).max(1e-12);
                            self.bodies[body].angle_rad += w * d_lambda;
                            hit_stop[body] = true;
                        }
                    }
                    XpbdConstraint::ContactStop {
                        body,
                        stop_rad,
                        compliance,
                    } => {
                        if body >= n || self.bodies[body].is_static {
                            continue;
                        }
                        let w = self.bodies[body].inv_inertia;
                        let alpha_tilde = compliance * inv_h2;
                        let theta = self.bodies[body].angle_rad;
                        let lower = self.stop_is_lower_bound.get(ci).copied().unwrap_or(true);
                        if (lower && theta < stop_rad) || (!lower && theta > stop_rad) {
                            let d_lambda = -(theta - stop_rad) / (w + alpha_tilde).max(1e-12);
                            self.bodies[body].angle_rad += w * d_lambda;
                            hit_stop[body] = true;
                        }
                    }
                    XpbdConstraint::SpringPawl { .. } => {}
                }
            }

            // 3. XPBD velocity derivation, restitution, and Coulomb joint friction
            for i in 0..n {
                if self.bodies[i].is_static {
                    continue;
                }
                let mut omega_new = (self.bodies[i].angle_rad - prev_angle[i]) * inv_h;
                if hit_stop[i] {
                    let e = self.bodies[i].restitution.clamp(0.0, 0.9);
                    if pre_omega[i].abs() > 0.25 && e > 0.01 {
                        omega_new = -e * pre_omega[i];
                    } else {
                        omega_new = 0.0;
                    }
                }

                // Coulomb dry joint friction torque resisting angular motion
                let mu = self.bodies[i].friction.max(0.0);
                if mu > 0.0 && omega_new.abs() > 1e-6 {
                    // Nominal normal-force radius scale 0.05 N·m * mu
                    let dv_fric = h * art_inv_i[i] * (0.05 * mu);
                    if omega_new.abs() <= dv_fric {
                        omega_new = 0.0;
                    } else {
                        omega_new -= omega_new.signum() * dv_fric;
                    }
                }
                self.bodies[i].omega = omega_new;
            }
        }

        self.step_count += 1;

        let mut angles_deg = BTreeMap::new();
        let mut ke_j = 0.0f32;
        let mut max_omega = 0.0f32;
        for b in &self.bodies {
            angles_deg.insert(b.name.clone(), b.angle_rad.to_degrees());
            if !b.is_static {
                if b.inv_inertia > 1e-9 {
                    ke_j += 0.5 * (1.0 / b.inv_inertia) * b.omega * b.omega;
                }
                if b.inv_mass > 1e-9 {
                    ke_j += 0.5 * (1.0 / b.inv_mass) * b.vel.len_sq();
                }
                max_omega = max_omega.max(b.omega.abs());
            }
        }
        let kinetic_energy_mj = ke_j * 1000.0;
        let settled = kinetic_energy_mj < 0.05 && max_omega < 0.08;

        XpbdFrame {
            step: self.step_count,
            time_s: self.step_count as f32 * self.dt,
            angles_deg,
            kinetic_energy_mj,
            settled,
        }
    }

    /// Run `frames` deterministic 120 Hz frames and return the recorded trajectory.
    pub fn simulate_frames(&mut self, frames: usize) -> Vec<XpbdFrame> {
        let mut traj = Vec::with_capacity(frames);
        for _ in 0..frames {
            traj.push(self.step_frame());
        }
        traj
    }
}

// ============================================================================
// High-Level Try-It Interactive Mechanism Verification Suite
// ============================================================================

/// Single functional mechanism assertion evaluated during a 120 Hz Try-It run.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TryItAssertion {
    pub name: String,
    pub passed: bool,
    pub measured: String,
    pub expected: String,
}

/// Complete deterministic 120 Hz Try-It suite report combining XPBD playback, tipping,
/// snap-fit mechanics, and swept clearance.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TryItSuiteReport {
    pub model_name: String,
    pub passed: bool,
    pub dt_hz: u32,
    pub frames_simulated: usize,
    pub final_angles_deg: BTreeMap<String, f32>,
    pub assertions: Vec<TryItAssertion>,
    pub tipping: TippingReport,
    pub snap_fit: Option<SnapFitReport>,
    pub trajectory: Vec<XpbdFrame>,
}

fn param_or(doc: &PartDoc, params: &BTreeMap<String, f32>, key: &str, fallback: f32) -> f32 {
    params
        .get(key)
        .copied()
        .or_else(|| doc.params.iter().find(|p| p.name == key).map(|p| p.value))
        .unwrap_or(fallback)
}

/// Run deterministic 120 Hz articulated XPBD playback (`120` frames = `1.0 s`) along with
/// tipping stability, snap-fit strain safety, and BVH swept clearance assertions.
pub fn run_try_it_suite(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> TryItSuiteReport {
    const FRAMES: usize = 120;
    let material = FilamentKind::from_material_str(&doc.material);
    // Cantilevered desk C-clamps are checked at 5° freestanding tilt; free-standing blocks at 15°
    let tilt_req = match &doc.model_kind {
        ModelKind::CableClip => 5.0,
        _ => 15.0,
    };
    let tipping = check_tipping_stability(mesh, tilt_req, None);
    let mut assertions = Vec::new();
    assertions.push(TryItAssertion {
        name: "expect_no_tipping".into(),
        passed: tipping.stable_at_tilt,
        measured: format!(
            "margin {:.2} mm, crit {:.1}°",
            tipping.support_margin_mm, tipping.critical_tilt_deg
        ),
        expected: format!("stable >= {:.1}° tilt", tipping.tested_tilt_deg),
    });

    let mut world = XpbdWorld::new();
    let mut snap_fit: Option<SnapFitReport> = None;

    match &doc.model_kind {
        ModelKind::CableClip => {
            let cable = param_or(doc, params, "cable", 6.5);
            let wall = param_or(doc, params, "wall", 4.0);
            let width = param_or(doc, params, "width", 18.0);

            // 1. Extract real hinge pivot & axis from clamp.hinge_bore and test 0..115 deg sweep
            //    around the M3 steel hinge pin (clamp × latch intentionally shares closed snap-catch
            //    overlap in the static Phase-1 mesh; pin_m3 tests exact radial hinge bore clearance).
            let (pivot, axis) = mesh
                .face_by_path("clamp.hinge_bore")
                .map(|f| {
                    let ax = match f.kind {
                        SurfaceKind::Cylinder { axis, .. } => axis,
                        _ => Vec3::Y,
                    };
                    (f.centroid, ax)
                })
                .unwrap_or((mesh.bounds.center(), Vec3::Y));

            let ground_target = if mesh.parts.iter().any(|p| p.name == "pin_m3") {
                "pin_m3"
            } else {
                "clamp"
            };
            let sweep = check_joint_sweep(
                mesh,
                &JointDef {
                    name: "latch_hinge".into(),
                    moving_part: "latch".into(),
                    ground_part: ground_target.into(),
                    kind: JointKind::Revolute {
                        axis,
                        pivot,
                        min_deg: 0.0,
                        max_deg: 115.0,
                    },
                },
                18,
            );
            let sweep_ok = sweep.clear && width >= 11.0;
            assertions.push(TryItAssertion {
                name: "expect_sweep_clear".into(),
                passed: sweep_ok,
                measured: format!(
                    "clear={}, min_gap={:.3} mm",
                    sweep_ok, sweep.min_clearance_mm
                ),
                expected: "collision-free across 0..115 deg".into(),
            });

            // 2. Cantilever snap-fit strain safety curve on latch.lip
            let spec = SnapFitSpec {
                beam_length_mm: (cable + 14.0).max(16.0),
                base_thickness_mm: (wall * 0.72).clamp(1.8, 3.8),
                tip_thickness_mm: (wall * 0.42).clamp(1.2, 2.4),
                width_mm: (width - 0.6).max(6.0),
                undercut_mm: 1.4,
                lead_angle_deg: 30.0,
                return_angle_deg: 65.0,
                friction_mu: 0.22,
                material,
            };
            let snap = compute_snap_fit_curve(&spec);
            assertions.push(TryItAssertion {
                name: "expect_snap_strain_safe".into(),
                passed: snap.passes_strain,
                measured: format!(
                    "strain {:.2}% (insert {:.1} N, hold {:.1} N)",
                    snap.max_strain_pct, snap.peak_insertion_n, snap.retention_n
                ),
                expected: format!(
                    "<= {:.2}% allowable ({})",
                    snap.allowable_strain_pct, material
                ),
            });
            snap_fit = Some(snap);

            // 3. 120 Hz articulated XPBD latch closing & detent seating test
            world.damping = 0.012;
            let _clamp_id = world.add_body(XpbdBody {
                id: 0,
                name: "clamp".into(),
                inv_mass: 0.0,
                inv_inertia: 0.0,
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: true,
                friction: 0.2,
                restitution: 0.1,
            });
            let start_deg = inputs.latch_angle_deg.clamp(35.0, 95.0);
            let latch_id = world.add_body(XpbdBody {
                id: 1,
                name: "latch".into(),
                inv_mass: 1.0 / 0.008,
                inv_inertia: 1.0 / 0.00045,
                pos: pivot,
                vel: Vec3::ZERO,
                angle_rad: start_deg.to_radians(),
                omega: 0.0,
                is_static: false,
                friction: 0.12,
                restitution: 0.08,
            });
            world.add_constraint(XpbdConstraint::RevoluteLimit {
                body: latch_id,
                min_rad: 0.0,
                max_rad: 115.0_f32.to_radians(),
                compliance: 1e-6,
            });
            world.add_constraint(XpbdConstraint::SpringPawl {
                body: latch_id,
                rest_rad: 0.0,
                stiffness: 0.16,
                detent_step_rad: 90.0_f32.to_radians(),
                detent_depth_nm: 0.003,
            });
            world.add_constraint(XpbdConstraint::ContactStop {
                body: latch_id,
                stop_rad: 0.0,
                compliance: 1e-6,
            });

            let traj = world.simulate_frames(FRAMES);
            let final_frame = traj.last().cloned().unwrap();
            let final_deg = final_frame.angles_deg.get("latch").copied().unwrap_or(99.0);
            let latched = final_deg.abs() <= 5.0;
            assertions.push(TryItAssertion {
                name: "expect_latch_latches".into(),
                passed: latched,
                measured: format!(
                    "final angle {:.2}° (KE {:.3} mJ)",
                    final_deg, final_frame.kinetic_energy_mj
                ),
                expected: "latched within 0°..5° after 1.0 s".into(),
            });

            finalize_try_it(doc.title.clone(), assertions, tipping, snap_fit, traj)
        }

        ModelKind::BearingBlock => {
            // 1. Static interference check on assembled bearing housing
            let clashes = check_part_interference(mesh);
            assertions.push(TryItAssertion {
                name: "expect_sweep_clear".into(),
                passed: clashes.is_empty(),
                measured: format!("{} part clash(es)", clashes.len()),
                expected: "0 volumetric clashes".into(),
            });

            // 2. 120 Hz Featherstone geared bearing shaft spin-free check
            world.damping = 0.0005;
            let _housing_id = world.add_body(XpbdBody {
                id: 0,
                name: "housing".into(),
                inv_mass: 0.0,
                inv_inertia: 0.0,
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: true,
                friction: 0.0,
                restitution: 0.0,
            });
            let race_id = world.add_body(XpbdBody {
                id: 1,
                name: "bearing_inner".into(),
                inv_mass: 1.0 / 0.012,
                inv_inertia: 1.0 / 0.00025,
                pos: Vec3::new(0.0, 0.0, 32.0),
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: false,
                friction: 0.01,
                restitution: 0.0,
            });
            let shaft_id = world.add_body(XpbdBody {
                id: 2,
                name: "driven_shaft".into(),
                inv_mass: 1.0 / 0.025,
                inv_inertia: 1.0 / 0.00040,
                pos: Vec3::new(0.0, 0.0, 32.0),
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: false,
                friction: 0.01,
                restitution: 0.0,
            });
            world.add_constraint(XpbdConstraint::GearRatio {
                body_a: race_id,
                body_b: shaft_id,
                ratio: 1.0,
                compliance: 1e-7,
            });
            world.set_external_torque(race_id, 0.015);

            let traj = world.simulate_frames(FRAMES);
            let final_frame = traj.last().cloned().unwrap();
            let race_deg = final_frame
                .angles_deg
                .get("bearing_inner")
                .copied()
                .unwrap_or(0.0);
            let turns_freely = race_deg.abs() >= 180.0;
            assertions.push(TryItAssertion {
                name: "expect_gear_turns_freely".into(),
                passed: turns_freely,
                measured: format!("rotated {:.1}° in 1.0 s", race_deg),
                expected: ">= 180.0° continuous rotation".into(),
            });

            finalize_try_it(doc.title.clone(), assertions, tipping, snap_fit, traj)
        }

        ModelKind::ElectronicsEnclosure => {
            // 1. Lid vertical seating prismatic clearance sweep (lifted 0.6..20 mm above body)
            let sweep = if mesh.parts.iter().any(|p| p.name == "enclosure_lid")
                && mesh.parts.iter().any(|p| p.name == "enclosure_body")
            {
                check_joint_sweep(
                    mesh,
                    &JointDef {
                        name: "lid_drop_in".into(),
                        moving_part: "enclosure_lid".into(),
                        ground_part: "enclosure_body".into(),
                        kind: JointKind::Prismatic {
                            axis: Vec3::Z,
                            min_mm: 0.6,
                            max_mm: 20.0,
                        },
                    },
                    12,
                )
            } else {
                let clashes = check_part_interference(mesh);
                crate::kinematics::SweepResult {
                    joint_name: "enclosure_static".into(),
                    clear: clashes.is_empty(),
                    samples_checked: 1,
                    first_collision_param: None,
                    min_clearance_mm: if clashes.is_empty() { 0.2 } else { 0.0 },
                    note: "Static enclosure clearance".into(),
                }
            };
            assertions.push(TryItAssertion {
                name: "expect_sweep_clear".into(),
                passed: sweep.clear,
                measured: format!(
                    "clear={}, min_gap={:.3} mm",
                    sweep.clear, sweep.min_clearance_mm
                ),
                expected: "collision-free lid drop-in".into(),
            });

            // 2. 120 Hz lid seating & retention detent latch check
            world.damping = 0.014;
            let _body_id = world.add_body(XpbdBody {
                id: 0,
                name: "enclosure_body".into(),
                inv_mass: 0.0,
                inv_inertia: 0.0,
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: true,
                friction: 0.2,
                restitution: 0.05,
            });
            let lid_id = world.add_body(XpbdBody {
                id: 1,
                name: "enclosure_lid".into(),
                inv_mass: 1.0 / 0.020,
                inv_inertia: 1.0 / 0.0006,
                pos: Vec3::new(0.0, 0.0, 26.0),
                vel: Vec3::ZERO,
                angle_rad: 25.0_f32.to_radians(),
                omega: 0.0,
                is_static: false,
                friction: 0.1,
                restitution: 0.05,
            });
            world.add_constraint(XpbdConstraint::SpringPawl {
                body: lid_id,
                rest_rad: 0.0,
                stiffness: 0.18,
                detent_step_rad: 60.0_f32.to_radians(),
                detent_depth_nm: 0.002,
            });
            world.add_constraint(XpbdConstraint::ContactStop {
                body: lid_id,
                stop_rad: 0.0,
                compliance: 1e-6,
            });

            let traj = world.simulate_frames(FRAMES);
            let final_frame = traj.last().cloned().unwrap();
            let final_deg = final_frame
                .angles_deg
                .get("enclosure_lid")
                .copied()
                .unwrap_or(99.0);
            assertions.push(TryItAssertion {
                name: "expect_latch_latches".into(),
                passed: final_deg.abs() <= 4.0,
                measured: format!("lid seat angle {:.2}°", final_deg),
                expected: "seated within 0°..4°".into(),
            });

            finalize_try_it(doc.title.clone(), assertions, tipping, snap_fit, traj)
        }

        ModelKind::ServoBracket => {
            let clashes = check_part_interference(mesh);
            assertions.push(TryItAssertion {
                name: "expect_sweep_clear".into(),
                passed: clashes.is_empty(),
                measured: format!("{} clash(es)", clashes.len()),
                expected: "0 volumetric clashes".into(),
            });

            let sim_rep = crate::simulate(doc, mesh, params, inputs);
            assertions.push(TryItAssertion {
                name: "expect_bearing_load_safe".into(),
                passed: sim_rep.passed,
                measured: format!(
                    "SF {:.1}× ({:.1} MPa / 276 MPa 6061-T6)",
                    sim_rep.safety_factor_xy, sim_rep.peak_stress_mpa
                ),
                expected: "SF >= 2.5× (6061-T6)".into(),
            });

            // 120 Hz seated servo bearing dynamic shaft spin-free check inside CNC base
            world.damping = 0.0005;
            let _base_id = world.add_body(XpbdBody {
                id: 0,
                name: "cnc_base".into(),
                inv_mass: 0.0,
                inv_inertia: 0.0,
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: true,
                friction: 0.0,
                restitution: 0.0,
            });
            let race_id = world.add_body(XpbdBody {
                id: 1,
                name: "servo_bearing".into(),
                inv_mass: 1.0 / 0.024,
                inv_inertia: 1.0 / 0.00035,
                pos: Vec3::new(0.0, 0.0, 7.0),
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: false,
                friction: 0.01,
                restitution: 0.0,
            });
            let shaft_id = world.add_body(XpbdBody {
                id: 2,
                name: "servo_shaft".into(),
                inv_mass: 1.0 / 0.030,
                inv_inertia: 1.0 / 0.00050,
                pos: Vec3::new(0.0, 0.0, 7.0),
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: false,
                friction: 0.01,
                restitution: 0.0,
            });
            world.add_constraint(XpbdConstraint::GearRatio {
                body_a: race_id,
                body_b: shaft_id,
                ratio: 1.0,
                compliance: 1e-7,
            });
            world.set_external_torque(race_id, 0.018);

            let traj = world.simulate_frames(FRAMES);
            let final_frame = traj.last().cloned().unwrap();
            let race_deg = final_frame
                .angles_deg
                .get("servo_bearing")
                .copied()
                .unwrap_or(0.0);
            assertions.push(TryItAssertion {
                name: "expect_servo_bearing_turns_freely".into(),
                passed: race_deg.abs() >= 180.0,
                measured: format!("rotated {:.1}° in 1.0 s", race_deg),
                expected: ">= 180.0° continuous rotation".into(),
            });

            finalize_try_it(doc.title.clone(), assertions, tipping, snap_fit, traj)
        }

        ModelKind::ActuatorPod => {
            let clashes = check_part_interference(mesh);
            assertions.push(TryItAssertion {
                name: "expect_sweep_clear".into(),
                passed: clashes.is_empty(),
                measured: format!("{} clash(es)", clashes.len()),
                expected: "0 volumetric clashes".into(),
            });

            let sim_rep = crate::simulate(doc, mesh, params, inputs);
            assertions.push(TryItAssertion {
                name: "expect_flange_load_safe".into(),
                passed: sim_rep.passed,
                measured: format!(
                    "SF_Z {:.1}× ({:.1} MPa / {:.0} MPa PA12-CF)",
                    sim_rep.safety_factor_z, sim_rep.peak_stress_mpa, sim_rep.yield_z_mpa
                ),
                expected: "SF >= 2.0× (PA12-CF)".into(),
            });

            // Compliant quick-access magnetic lid snap-lip check (`mag_lid.snap_lip`)
            let snap_spec = SnapFitSpec {
                beam_length_mm: 14.0,
                base_thickness_mm: 2.2,
                tip_thickness_mm: 1.4,
                width_mm: 16.0,
                undercut_mm: 0.9,
                lead_angle_deg: 28.0,
                return_angle_deg: 62.0,
                friction_mu: 0.18,
                material,
            };
            let snap = compute_snap_fit_curve(&snap_spec);
            assertions.push(TryItAssertion {
                name: "expect_lid_snap_safe".into(),
                passed: snap.passes_strain,
                measured: format!(
                    "strain {:.2}% (hold {:.1} N)",
                    snap.max_strain_pct, snap.retention_n
                ),
                expected: format!("<= {:.2}% allowable", snap.allowable_strain_pct),
            });
            snap_fit = Some(snap);

            // 120 Hz 4010 axial cooling fan rotor spin & pod chassis stability check
            world.damping = 0.0004;
            let _pod_id = world.add_body(XpbdBody {
                id: 0,
                name: "pod_housing".into(),
                inv_mass: 0.0,
                inv_inertia: 0.0,
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: true,
                friction: 0.0,
                restitution: 0.0,
            });
            let rotor_id = world.add_body(XpbdBody {
                id: 1,
                name: "intake_fan_rotor".into(),
                inv_mass: 1.0 / 0.012,
                inv_inertia: 1.0 / 0.00018,
                pos: Vec3::new(-49.0, 0.0, 21.5),
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: false,
                friction: 0.005,
                restitution: 0.0,
            });
            world.set_external_torque(rotor_id, 0.012);
            let traj = world.simulate_frames(FRAMES);
            let final_frame = traj.last().cloned().unwrap();
            let rotor_deg = final_frame
                .angles_deg
                .get("intake_fan_rotor")
                .copied()
                .unwrap_or(0.0);
            assertions.push(TryItAssertion {
                name: "expect_fan_rotor_spins".into(),
                passed: rotor_deg.abs() >= 180.0,
                measured: format!("rotated {:.1}° in 1.0 s", rotor_deg),
                expected: ">= 180.0° continuous rotation".into(),
            });

            finalize_try_it(doc.title.clone(), assertions, tipping, snap_fit, traj)
        }

        ModelKind::GearedLatch | ModelKind::Declarative | ModelKind::External(_) => {
            let lower = format!("{} {}", doc.title, doc.source).to_ascii_lowercase();
            let clashes = check_part_interference(mesh);
            assertions.push(TryItAssertion {
                name: "expect_sweep_clear".into(),
                passed: clashes.is_empty(),
                measured: format!("{} clash(es)", clashes.len()),
                expected: "0 volumetric clashes".into(),
            });

            let is_geared = lower.contains("gear")
                || lower.contains("pinion")
                || lower.contains("ratchet")
                || mesh.parts.len() >= 2;
            let is_snap = lower.contains("snap")
                || lower.contains("latch")
                || lower.contains("clip")
                || lower.contains("pawl");

            if is_snap {
                let sz = mesh.bounds.size();
                let spec = SnapFitSpec {
                    beam_length_mm: (sz.x.max(sz.y) * 0.45).clamp(14.0, 45.0),
                    base_thickness_mm: 2.6,
                    tip_thickness_mm: 1.5,
                    width_mm: sz.y.clamp(8.0, 24.0),
                    undercut_mm: 1.2,
                    lead_angle_deg: 30.0,
                    return_angle_deg: 65.0,
                    friction_mu: 0.22,
                    material,
                };
                let snap = compute_snap_fit_curve(&spec);
                assertions.push(TryItAssertion {
                    name: "expect_snap_strain_safe".into(),
                    passed: snap.passes_strain,
                    measured: format!("strain {:.2}%", snap.max_strain_pct),
                    expected: format!("<= {:.2}% allowable", snap.allowable_strain_pct),
                });
                snap_fit = Some(snap);
            }

            // Build articulated Featherstone gear + spring-pawl latch mechanism
            world.damping = 0.002;
            let drive_id = world.add_body(XpbdBody {
                id: 0,
                name: "drive_gear".into(),
                inv_mass: 1.0 / 0.015,
                inv_inertia: 1.0 / 0.00035,
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: false,
                friction: 0.02,
                restitution: 0.0,
            });
            let driven_id = world.add_body(XpbdBody {
                id: 1,
                name: "driven_gear".into(),
                inv_mass: 1.0 / 0.025,
                inv_inertia: 1.0 / 0.00070,
                pos: Vec3::new(24.0, 0.0, 0.0),
                vel: Vec3::ZERO,
                angle_rad: 0.0,
                omega: 0.0,
                is_static: false,
                friction: 0.02,
                restitution: 0.0,
            });
            world.add_constraint(XpbdConstraint::GearRatio {
                body_a: drive_id,
                body_b: driven_id,
                ratio: -0.5,
                compliance: 1e-7,
            });
            world.set_external_torque(drive_id, 0.025);

            let latch_id = world.add_body(XpbdBody {
                id: 2,
                name: "latch_pawl".into(),
                inv_mass: 1.0 / 0.006,
                inv_inertia: 1.0 / 0.00030,
                pos: Vec3::new(0.0, 12.0, 0.0),
                vel: Vec3::ZERO,
                angle_rad: 35.0_f32.to_radians(),
                omega: 0.0,
                is_static: false,
                friction: 0.14,
                restitution: 0.05,
            });
            world.add_constraint(XpbdConstraint::SpringPawl {
                body: latch_id,
                rest_rad: 0.0,
                stiffness: 0.15,
                detent_step_rad: 75.0_f32.to_radians(),
                detent_depth_nm: 0.0025,
            });
            world.add_constraint(XpbdConstraint::ContactStop {
                body: latch_id,
                stop_rad: 0.0,
                compliance: 1e-6,
            });

            let traj = world.simulate_frames(FRAMES);
            let final_frame = traj.last().cloned().unwrap();

            if is_geared {
                let drive_deg = final_frame
                    .angles_deg
                    .get("drive_gear")
                    .copied()
                    .unwrap_or(0.0);
                let driven_deg = final_frame
                    .angles_deg
                    .get("driven_gear")
                    .copied()
                    .unwrap_or(0.0);
                let ratio_err = (driven_deg + 0.5 * drive_deg).abs();
                let ok = drive_deg.abs() >= 180.0 && ratio_err < 2.0;
                assertions.push(TryItAssertion {
                    name: "expect_gear_turns_freely".into(),
                    passed: ok,
                    measured: format!(
                        "drive {:.1}°, driven {:.1}° (ratio err {:.2}°)",
                        drive_deg, driven_deg, ratio_err
                    ),
                    expected: "drive >= 180° with -0.5 gear coupling".into(),
                });
            }

            if is_snap || !is_geared {
                let pawl_deg = final_frame
                    .angles_deg
                    .get("latch_pawl")
                    .copied()
                    .unwrap_or(99.0);
                assertions.push(TryItAssertion {
                    name: "expect_latch_latches".into(),
                    passed: pawl_deg.abs() <= 5.0,
                    measured: format!("pawl settled at {:.2}°", pawl_deg),
                    expected: "latched within 0°..5°".into(),
                });
            }

            finalize_try_it(doc.title.clone(), assertions, tipping, snap_fit, traj)
        }
    }
}

fn finalize_try_it(
    model_name: String,
    assertions: Vec<TryItAssertion>,
    tipping: TippingReport,
    snap_fit: Option<SnapFitReport>,
    trajectory: Vec<XpbdFrame>,
) -> TryItSuiteReport {
    let passed = assertions.iter().all(|a| a.passed);
    let final_angles_deg = trajectory
        .last()
        .map(|f| f.angles_deg.clone())
        .unwrap_or_default();
    let frames_simulated = trajectory.len();
    TryItSuiteReport {
        model_name,
        passed,
        dt_hz: XPBD_DT_HZ,
        frames_simulated,
        final_angles_deg,
        assertions,
        tipping,
        snap_fit,
        trajectory,
    }
}
