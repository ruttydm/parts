#![forbid(unsafe_code)]
use parts_geom::{
    HarnessReport, Vec3, WireSpec, parse_kicad_pcb, route_wire_harness,
    sample_foc_controller_kicad_pcb,
};
use parts_sim::{HeatSource, circuit::*, multibody::*};
use std::f64::consts::FRAC_PI_2;

fn close(actual: f64, expected: f64, tol: f64) {
    assert!(
        (actual - expected).abs() < tol,
        "actual {actual}, expected {expected} ± {tol}"
    );
}

fn harness(awg: u8) -> HarnessReport {
    route_wire_harness(
        &[WireSpec {
            name: "feed".into(),
            from_label: BUS.into(),
            to_label: "drive".into(),
            start: Vec3::new(0., 0., 0.),
            end: Vec3::new(180., 0., 0.),
            start_tangent: Vec3::X,
            end_tangent: Vec3::X,
            awg,
            min_bend_radius_mm: 0.,
            color_rgb: [1., 0., 0.],
            connector_start: None,
            connector_end: None,
        }],
        None,
        1.,
        0.,
    )
}
fn budget(amps: f64) -> PowerBudgetSpec {
    use CircuitComponent::*;
    PowerBudgetSpec {
        battery: BatterySpec {
            pack: LipoPack::S6,
            capacity_mah: 5000.,
            internal_ohm: 0.038,
        },
        nominal_duty: 0.4,
        peak_duty: 1.,
        board_supply: "5V".into(),
        components: vec![
            MosfetSwitch {
                name: "U2".into(),
                from: "drive".into(),
                to: "phase".into(),
                on: true,
                r_ds_on_ohm: 0.012,
                switching_s: 80e-9,
                frequency_hz: 20000.,
            },
            MotorLoad {
                name: "FOC".into(),
                from: "phase".into(),
                to: GROUND.into(),
                amps,
                winding_ohm: 0.08,
            },
            BuckRegulator {
                name: "buck".into(),
                input: BUS.into(),
                output: "5V".into(),
                volts: 5.,
                efficiency: 0.9,
            },
        ],
        traces: vec![TraceSpec {
            net: "PHASE_A".into(),
            branch: "FOC".into(),
            width_mm: 6.,
            thickness_um: 70.,
            rise_c: 20.,
            internal: false,
        }],
    }
}

#[test]
fn routed_pack_kcl_heat_and_runtime() {
    let board = parse_kicad_pcb(&sample_foc_controller_kicad_pcb()).unwrap();
    let route = harness(16);
    close(route.wires[0].cut_length_mm.into(), 180., 1e-4);
    let r = analyze_mechatronic_power(&board, &route, &budget(12.)).unwrap();
    assert!(r.diagnostics.is_empty(), "{:?}", r.diagnostics);
    let b = &r.peak.branches;
    let v = &r.peak.node_volts;
    let controller_w = f64::from(1.4_f32);
    let buck_w = controller_w / 0.9;
    let switching = 0.5 * 12. * 80e-9 * 20000.;
    let wire_a = 12. + switching;
    // Independent high-voltage root of V² - (Voc - R I) V + R P = 0.
    let bus = |current: f64| {
        let e = 22.2 - 0.038 * current;
        (e + (e * e - 4. * 0.038 * buck_w).sqrt()) / 2.
    };
    let peak_a = wire_a + buck_w / bus(wire_a);
    let idle_a = buck_w / bus(0.);
    let wire_r = 0.0023712158098985747;
    let drive = bus(wire_a) - wire_r * wire_a;
    close(r.bus_v, bus(wire_a), 1e-9);
    close(r.sag_v, peak_a * 0.038, 1e-9);
    close(r.peak_current_a, peak_a, 1e-9);
    close(r.idle_current_a, idle_a, 1e-9);
    close(v["drive"], drive, 1e-7);
    close(v["phase"], drive - 12. * 0.012, 1e-7);
    close(v["5V"], 5., 1e-10);
    close(b["feed"].current_a, wire_a, 1e-10);
    close(
        b["feed"].drop_pct.unwrap(),
        100. * wire_r * wire_a / r.bus_v,
        1e-6,
    );
    close(b["feed"].heat_w, wire_a.powi(2) * wire_r, 1e-6);
    close(
        b["U2"].heat_w,
        12_f64.powi(2) * 0.012 + drive * switching,
        1e-7,
    );
    close(b["FOC"].heat_w, 144. * 0.08, 1e-10);
    close(b["buck"].current_a, controller_w / 5., 1e-9);
    close(b["buck"].auxiliary_a + b["feed"].current_a, peak_a, 1e-9);
    close(b["buck"].heat_w, buck_w - controller_w, 1e-9);
    close(r.peak_minutes, 300. / peak_a, 1e-8);
    close(
        r.nominal_minutes,
        300. / (0.4 * peak_a + 0.6 * idle_a),
        1e-8,
    );
    let mcu = r
        .thermal_loads
        .iter()
        .find(|h| h.name == "U1")
        .unwrap()
        .heat_source(&HeatSource::default());
    close(mcu.power_w, controller_w, 1e-9);
    assert!(mcu.area_mm2 > 0.);
    let mechanical = 12. * v["phase"] - b["FOC"].heat_w;
    let heat: f64 = r.thermal_loads.iter().map(|h| h.power_w).sum();
    close(mechanical + heat, 22.2 * peak_a, 1e-7);
    close(
        r.efficiency_pct,
        100. * (mechanical + controller_w) / (22.2 * peak_a),
        1e-8,
    );
}

#[test]
fn overloaded_26_awg_and_thin_internal_trace() {
    let board = parse_kicad_pcb(&sample_foc_controller_kicad_pcb()).unwrap();
    let mut spec = budget(30.);
    spec.traces[0].internal = true;
    spec.traces[0].width_mm = 0.15;
    let r = analyze_mechatronic_power(&board, &harness(26), &spec).unwrap();
    for key in ["feed", "PHASE_A"] {
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.contains("#AMPACITY!") && d.contains(key))
        );
    }
    spec.traces[0].net = "absent".into();
    assert!(analyze_mechatronic_power(&board, &harness(26), &spec).is_err());
}
#[test]
fn mna_floating_source_and_rejected_singular_network() {
    use CircuitComponent::*;
    let network = [
        VoltageSource {
            name: "s".into(),
            from: "a".into(),
            to: "b".into(),
            volts: 10.,
        },
        Resistor {
            name: "r1".into(),
            from: "a".into(),
            to: "0".into(),
            ohms: 2.,
        },
        Resistor {
            name: "r2".into(),
            from: "b".into(),
            to: "0".into(),
            ohms: 3.,
        },
        CurrentSource {
            name: "load".into(),
            from: "a".into(),
            to: "0".into(),
            amps: 1.,
        },
    ];
    let s = solve_dc_mna(&network).unwrap();
    close(s.node_volts["a"], 2.8, 1e-12);
    close(s.node_volts["b"], -7.2, 1e-12);
    close(s.branches["s"].current_a, -2.4, 1e-12);
    assert!(solve_dc_mna(&network[..1]).is_err());
    assert!(solve_dc_mna(&[network[0].clone(), network[0].clone()]).is_err());
}

fn arm() -> ArticulatedTree {
    let links = ["base", "elbow", "wrist"]
        .into_iter()
        .enumerate()
        .map(|(i, name)| LinkBody {
            name: name.into(),
            parent: i.checked_sub(1),
            offset_m: if i == 0 { [0.; 3] } else { [0.1, 0., 0.] },
            joint: JointModel::Revolute([0., 0., 1.]),
            inertia: SpatialInertia {
                mass_kg: 0.2,
                com_m: [0.05, 0., 0.],
                tensor: [[0.001, 0., 0.], [0., 0.001, 0.], [0., 0., 0.001]],
            },
            limits: Some([-2.8, 2.8]),
            damping: 0.005,
            friction: 0.,
            effort_limit: 1.8,
        })
        .collect();
    ArticulatedTree {
        links,
        gravity: [0., 0., -9.81],
    }
}
fn mixed() -> ArticulatedTree {
    let mut t = arm();
    t.links[0].joint = JointModel::Revolute([0., 1., 0.]);
    t.links[1].joint = JointModel::Prismatic([0.6, 0., 0.8]);
    t.links[1].offset_m = [0.1, 0.2, 0.3];
    t.links[1].inertia.tensor = [
        [0.004, 0.0004, -0.0002],
        [0.0004, 0.005, 0.0003],
        [-0.0002, 0.0003, 0.006],
    ];
    for l in &mut t.links {
        l.effort_limit = 100.;
        l.friction = 0.03;
    }
    let mut fixed = t.links[2].clone();
    fixed.name = "payload".into();
    fixed.joint = JointModel::Fixed;
    fixed.limits = None;
    fixed.parent = Some(0);
    t.links.push(fixed);
    t
}

#[test]
fn spatial_power_duality_and_aba_rnea_identity() {
    let x = SpatialTransform::new([1., 2., -3.], [0.6, 0., 0.8], 1.2);
    let v = SpatialVec([1., 0.4, -5., 3., 1., 2.]);
    let f = SpatialVec([0.3, 1., 3., 2., 5., 4.]);
    close(x.motion(v).dot(f), v.dot(x.force_to_parent(f)), 1e-12);
    close(v.cross_motion(f).dot(f), -f.dot(v.cross_force(f)), 1e-12);
    for tree in [arm(), mixed()] {
        for i in 0..24 {
            let u = i as f64 / 24.;
            let q = [0.9 - u, 0.2 * u, -0.8 + u];
            let qd = [0.8 * u, 0.3, -1.1];
            let qdd = [2.5 - u, -3.1 * u, 0.3];
            let tau = rnea_inverse_dynamics(&tree, &q, &qd, &qdd).unwrap();
            let recovered = aba_forward_dynamics(&tree, &q, &qd, &tau).unwrap();
            for (a, b) in recovered.iter().zip(qdd) {
                close(*a, b, 1e-9);
            }
        }
    }
    let mut t = arm();
    t.links[0].parent = Some(1);
    assert!(aba_forward_dynamics(&t, &[0.; 3], &[0.; 3], &[0.; 3]).is_err());
}

#[test]
fn gravity_sign_and_500_step_double_pendulum_energy() {
    let mut t = arm();
    t.links.truncate(2);
    for l in &mut t.links {
        l.joint = JointModel::Revolute([0., 1., 0.]);
        l.damping = 0.;
        l.limits = None;
    }
    let hold = rnea_inverse_dynamics(&t, &[0.; 2], &[0.; 2], &[0.; 2]).unwrap();
    close(hold[0], -0.2 * 9.81 * 0.2, 1e-12);
    close(hold[1], -0.2 * 9.81 * 0.05, 1e-12);
    // Closed-form COM speeds and heights, independent of spatial transforms.
    let energy = |[a, b]: [f64; 2], [u, v]: [f64; 2]| {
        let w = u + v;
        let v1sq = (0.05 * u).powi(2);
        let v2sq = (0.1 * u).powi(2) + (0.05 * w).powi(2) + 0.01 * u * w * b.cos();
        0.1 * (v1sq + v2sq) + 0.0005 * (u * u + w * w)
            - 0.2 * 9.81 * (0.15 * a.sin() + 0.05 * (a + b).sin())
    };
    let mut q = [0.35, 0.85];
    let mut qd = [0.2, -0.35];
    let e0 = energy(q, qd);
    let mut drift = 0_f64;
    for _ in 0..500 {
        rk4_step(&t, &mut q, &mut qd, &[0.; 2], 0.002).unwrap();
        drift = drift.max(((energy(q, qd) - e0) / e0).abs());
    }
    assert!(drift < 0.001, "relative energy drift {drift}");
}

fn config(mode: ControlMode<'_>) -> ControllerConfig<'_> {
    ControllerConfig {
        mode,
        initial_q: vec![0.; 3],
        initial_qd: vec![0.; 3],
        motors: vec![
            MotorThermal {
                effort_per_amp: 0.2,
                winding_ohm: 0.2,
                thermal_k_per_w: 3.,
                heat_capacity_j_per_k: 10.
            };
            3
        ],
        ambient_c: 25.,
        dt_s: 0.001,
        duration_s: 1.5,
        support_polygon_m: vec![[-0.3, -0.3], [0.3, -0.3], [0.3, 0.3], [-0.3, 0.3]],
    }
}
fn gains() -> Vec<PidGains> {
    vec![
        PidGains {
            kp: 4.,
            ki: 0.05,
            kd: 0.28
        };
        3
    ]
}
#[test]
fn pid_90_degree_tracking_heat_and_zmp() {
    let mut c = config(ControlMode::PidJoint {
        target: vec![FRAC_PI_2; 3],
        gains: gains(),
    });
    let report = run_closed_loop_simulation(&arm(), &mut c).unwrap();
    assert!(report.stable);
    let first = &report.steps[0];
    assert!(first.saturated.iter().all(|v| *v));
    close(first.zmp_m.unwrap()[0], 0.15, 1e-10);
    close(first.tip_margin_m.unwrap(), 0.15, 1e-10);
    for step in &report.steps[1300..] {
        for q in &step.state.q {
            close(*q, FRAC_PI_2, 1_f64.to_radians());
        }
    }
    assert!(report.final_state.winding_c.iter().all(|v| *v > 25.));
    c.duration_s = 0.001;
    c.support_polygon_m = vec![[0.01, 0.01], [0.01, -0.01], [-0.01, -0.01], [-0.01, 0.01]];
    let tipped = run_closed_loop_simulation(&arm(), &mut c).unwrap();
    assert!(!tipped.stable);
    close(tipped.steps[0].tip_margin_m.unwrap(), -0.14, 1e-10);
}

#[test]
fn current_loop_thermal_solution_spline_and_json_step_callback() {
    let mut c = config(ControlMode::FocTorque {
        iq_a: vec![2., 0., 0.],
    });
    c.dt_s = 0.002;
    c.duration_s = 0.04;
    let foc = run_closed_loop_simulation(&arm(), &mut c).unwrap();
    close(
        foc.final_state.winding_c[0],
        25. + 4. * 0.2 * 3. * (1. - (-0.04_f64 / 30.).exp()),
        1e-12,
    );
    let mut calls = 0;
    let mut callback = |s: &ControllerIpcStep| {
        assert_eq!(calls, s.step);
        let line = s.to_json_line()?;
        assert!(line.starts_with("{\"step\":") && line.ends_with("}\n"));
        assert_eq!(line.lines().count(), 1);
        for bad in [
            "[1,2]",
            "[NaN,0,0]",
            "[00,0,0]",
            "[.5,0,0]",
            "[+1,0,0]",
            "[1,2,3]\n[4,5,6]",
        ] {
            assert!(s.parse_effort_line(bad).is_err());
        }
        calls += 1;
        s.parse_effort_line("[4e-1, 0, 0]\n")
    };
    let mut custom = config(ControlMode::CustomStepCallback(&mut callback));
    custom.dt_s = c.dt_s;
    custom.duration_s = c.duration_s;
    let stepped = run_closed_loop_simulation(&arm(), &mut custom).unwrap();
    assert_eq!(calls, 20);
    assert_eq!(stepped.final_state.q, foc.final_state.q);
    c.mode = ControlMode::TrajectorySpline {
        target: vec![0.4; 3],
        duration_s: 0.3,
        gains: gains(),
    };
    c.duration_s = 1.;
    let spline = run_closed_loop_simulation(&arm(), &mut c).unwrap();
    assert_eq!(spline.steps[0].effort, vec![0.; 3]);
    for q in &spline.final_state.q {
        close(*q, 0.4, 0.01);
    }
}

#[test]
fn ten_thousand_reversed_bends() {
    let mut spec = HarnessFlexSpec {
        wire: "feed".into(),
        joint: "elbow".into(),
        cycles: 10000,
        strand_radius_mm: Some(0.05),
        sweep_radius_mm: 10.,
        ductility_coefficient: 0.5,
        ductility_exponent: -0.5,
    };
    let route = harness(16);
    let fatigue = analyze_harness_flex_fatigue(&route, &spec).unwrap();
    close(fatigue.strain_amplitude, 0.005, 1e-12);
    close(fatigue.cycles_to_failure, 5000., 1e-8);
    assert!(fatigue.diagnostic.unwrap().starts_with("#FATIGUE!"));
    spec.sweep_radius_mm = 40.;
    let ok = analyze_harness_flex_fatigue(&route, &spec).unwrap();
    close(ok.damage_fraction, 0.125, 1e-10);
    assert!(ok.diagnostic.is_none());
}

#[test]
fn robot_formats_keep_mass_full_tensor_joint_frames_and_actuators() {
    let mut t = mixed();
    let mj = export_mujoco_mjcf(&t).unwrap();
    let usd = export_isaac_usd(&t).unwrap();
    let sdf = export_ros2_sdf(&t).unwrap();
    verify_usd_inertia(&usd, t.links[1].inertia.tensor);
    for l in &t.links {
        assert!(mj.contains(&format!("<body name=\"{}\"", l.name)));
        assert!(usd.contains(&format!("def Xform \"{}\"", l.name)));
        assert!(sdf.contains(&format!("<link name=\"{}\"", l.name)));
        for model in [&usd, &sdf] {
            assert!(model.contains(&format!("\"j_{}\"", l.name)));
        }
    }
    assert_eq!(mj.matches("<motor ").count(), 3);
    assert_eq!(mj.matches("<inertial ").count(), 4);
    assert!(mj.contains("fullinertia=\"0.004 0.005 0.006 0.0004 -0.0002 0.0003\""));
    assert!(mj.contains("type=\"slide\" axis=\"0.6 0 0.8\""));
    assert!(usd.starts_with("#usda 1.0"));
    assert_eq!(usd.matches("physics:diagonalInertia").count(), 4);
    assert_eq!(usd.matches("physics:mass = 0.2").count(), 4);
    assert_eq!(usd.matches("physics:maxForce = 100").count(), 3);
    assert!(usd.contains("PhysicsPrismaticJoint"));
    assert!(usd.contains("PhysicsFixedJoint"));
    assert!(sdf.contains("<ixz>-0.0002</ixz>"));
    assert_eq!(sdf.matches("<mass>0.2</mass>").count(), 4);
    assert_eq!(sdf.matches("ApplyJointForce").count(), 3);
    assert!(sdf.contains("<parent>base</parent><child>payload</child>"));
    assert!(sdf.contains("<damping>0.005</damping>"));
    t.links[0].name = "invalid<&".into();
    assert!(export_mujoco_mjcf(&t).is_err());
    assert!(export_isaac_usd(&t).is_err());
    assert!(export_ros2_sdf(&t).is_err());
}

// Reconstruct R diag(I) R^T from the actual serialized principal moments and
// scalar-first quaternion. A cyclic axis permutation alone can hide a bad fit.
fn verify_usd_inertia(usd: &str, expected: Matrix3) {
    let elbow = usd.split_once("def Xform \"elbow\"").unwrap().1;
    let read = |field: &str| -> Vec<f64> {
        elbow
            .split_once(field)
            .unwrap()
            .1
            .split_once('(')
            .unwrap()
            .1
            .split_once(')')
            .unwrap()
            .0
            .split(',')
            .map(|s| s.trim().parse().unwrap())
            .collect()
    };
    let d = read("physics:diagonalInertia");
    let [w, x, y, z]: [f64; 4] = read("physics:principalAxes").try_into().unwrap();
    close(w * w + x * x + y * y + z * z, 1., 1e-12);
    let r = [
        [
            1. - 2. * (y * y + z * z),
            2. * (x * y - w * z),
            2. * (x * z + w * y),
        ],
        [
            2. * (x * y + w * z),
            1. - 2. * (x * x + z * z),
            2. * (y * z - w * x),
        ],
        [
            2. * (x * z - w * y),
            2. * (y * z + w * x),
            1. - 2. * (x * x + y * y),
        ],
    ];
    for (i, row) in expected.iter().enumerate() {
        for (j, &entry) in row.iter().enumerate() {
            close((0..3).map(|k| r[i][k] * r[j][k] * d[k]).sum(), entry, 1e-12);
        }
    }
}

#[test]
fn accelerating_slider_moves_zmp_and_saturates() {
    let mut t = arm();
    t.links.truncate(1);
    let l = &mut t.links[0];
    l.joint = JointModel::Prismatic([1., 0., 0.]);
    l.offset_m = [0., 0., 0.5];
    l.effort_limit = 0.4;
    l.limits = Some([-0.01, 0.01]);
    let mut c = config(ControlMode::FocTorque { iq_a: vec![10.] });
    c.motors.truncate(1);
    c.initial_q.truncate(1);
    c.initial_qd.truncate(1);
    c.duration_s = 0.15;
    let result = run_closed_loop_simulation(&t, &mut c).unwrap();
    let step = &result.steps[0];
    close(step.effort[0], 0.4, 1e-12);
    close(step.zmp_m.unwrap()[0], 0.05 - 0.5 * 2. / 9.81, 1e-12);
    close(result.final_state.q[0], 0.01, 1e-12);
    close(result.final_state.qd[0], 0., 1e-12);
    t.gravity = [0.; 3];
    let free = run_closed_loop_simulation(&t, &mut c).unwrap();
    assert!(!free.stable && free.steps[0].zmp_m.is_none());
}
