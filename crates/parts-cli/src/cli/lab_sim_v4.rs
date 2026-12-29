#![forbid(unsafe_code)]
//! Physical measurements, test matrices, circuit budgets and closed-loop simulation.
use super::{V4Args, V4Output, V4Result, declarations};
use parts_geom::{SceneMesh, Vec3};
use parts_lang::PartDoc;
use parts_proof::{metrology::*, testbench::*};
use parts_sim::{circuit::*, multibody::*};
use serde_json::json;
use std::{fmt::Write, path::Path};

pub(crate) fn synthetic(mesh: &SceneMesh, tolerance_mm: f32) -> ScanDiffReport {
    let pose = RigidTransform::from_axis_angle(Vec3::Z, 0.02, Vec3::new(0.25, -0.1, 0.15));
    let cloud = sample_synthetic_scan(mesh, pose, [1.; 3], 0.005, 5878);
    run_scan_diff(
        mesh,
        &cloud,
        &ScanDiffOptions {
            tolerance_mm,
            initial_pose: Some(pose.inverse()),
            ..Default::default()
        },
    )
}

fn diagnostics(items: &[parts_proof::CheckItem]) -> Vec<serde_json::Value> {
    items
        .iter()
        .map(|item| {
            json!({"code":item.code.as_str(),"detail":item.detail,
        "face":item.face,"measured":item.measured,"limit":item.limit})
        })
        .collect()
}

pub(super) fn scan(args: &V4Args, mesh: &SceneMesh) -> V4Result {
    let tolerance_mm = args.number("--tol", 0.10)? as f32;
    let r = if let Some(path) = &args.scan {
        run_scan_diff(
            mesh,
            &load_point_cloud(path)?,
            &ScanDiffOptions {
                tolerance_mm,
                ..Default::default()
            },
        )
    } else {
        synthetic(mesh, tolerance_mm)
    };
    if args.get("--cal-out").is_some() {
        let fit = fit_machine_calibration_from_scan(&r, &parts_proof::default_calibration())?;
        args.write("--cal-out", &fit.parts_lock_patch)?;
    }
    let mut text = format!(
        "ICP RMS {:.5} mm   p95 {:.5} mm   {} samples\n",
        r.rms_mm,
        r.p95_mm,
        r.points.len()
    );
    for p in &r.gdt.planes {
        let _ = writeln!(text, "{}   flatness {:.4} mm", p.face_path, p.flatness_mm);
    }
    for c in &r.gdt.cylinders {
        let _ = writeln!(
            text,
            "{}   cylindricity {:.4} mm   perpendicularity {}   true position {:.4} mm",
            c.face_path,
            c.cylindricity_mm,
            c.perpendicularity_mm
                .map_or("n/a".into(), |x| format!("{x:.4} mm")),
            c.true_position_mm
        );
    }
    for item in &r.diagnostics {
        let _ = writeln!(text, "#METROLOGY! {}", item.detail);
    }
    Ok(V4Output::new(
        json!({"synthetic":args.scan.is_none(),"passed":r.passed,"rms_mm":r.rms_mm,
        "iterations":r.iterations,"transform":r.transform,"p95_mm":r.p95_mm,"tolerance_mm":tolerance_mm,
        "samples":r.points.len(),"gdt":r.gdt,"diagnostics":diagnostics(&r.diagnostics),"cal_out":args.get("--cal-out")}),
        text,
        !r.passed,
    ))
}

fn nominal(doc: &PartDoc, mesh: &SceneMesh, key: &str) -> Result<(String, f32), String> {
    let unnamed = key.is_empty() || key.bytes().all(|b| b.is_ascii_digit());
    for p in &doc.params {
        if !unnamed && p.name != key {
            continue;
        }
        let factor = match p.unit.as_str() {
            "mm" => 1.,
            "cm" => 10.,
            "in" => 25.4,
            _ => continue,
        };
        return Ok((p.name.clone(), p.value * factor));
    }
    let mut faces = mesh
        .faces
        .iter()
        .filter(|f| {
            !f.is_bought && (unnamed || f.path == key || f.path.rsplit('.').next() == Some(key))
        })
        .filter_map(|f| Some((f.path.clone(), f.diameter_mm()?)));
    if let Some(hit) = faces.next()
        && faces.next().is_none()
    {
        return Ok(hit);
    }
    Err(format!(
        "#REF! expected a length parameter or unambiguous diameter for '{key}'"
    ))
}

pub(super) fn lab(args: &V4Args, doc: &PartDoc, mesh: &SceneMesh) -> V4Result {
    let raw = args.get("--caliper").ok_or("missing --caliper")?;
    let data = if Path::new(raw).is_file() || raw.ends_with(".csv") {
        std::fs::read(raw).map_err(|e| format!("{raw}: {e}"))?
    } else {
        raw.as_bytes().to_owned()
    };
    let tolerance = args.number("--tol", 0.1)? as f32;
    let mut rows = vec![];
    let mut errors = vec![];
    let mut text = String::new();
    for reading in parse_caliper_stream(data)? {
        let (feature, mm) = nominal(doc, mesh, &reading.feature)?;
        let error = reconcile_caliper_against_nominal(&reading, mm, tolerance);
        let status = if error.is_none() {
            "PASS"
        } else {
            "#METROLOGY!"
        };
        let _ = writeln!(
            text,
            "{status}  {feature}   {:.4} mm   nominal {mm:.4} mm",
            reading.value_mm
        );
        rows.push(json!({"reading":reading,"feature":feature,"nominal_mm":mm,"delta_mm":reading.value_mm-mm,"passed":error.is_none()}));
        errors.extend(error);
    }
    if rows.is_empty() {
        return Err("empty caliper stream".into());
    }
    Ok(V4Output::new(
        json!({"readings":rows,"diagnostics":diagnostics(&errors),"passed":errors.is_empty()}),
        text,
        !errors.is_empty(),
    ))
}

pub(super) fn test(args: &V4Args) -> V4Result {
    let r = run_parttest(&args.file)?;
    if args.get("--junit").is_some() {
        args.write("--junit", &to_junit_xml(&r))?;
    }
    let mut text = String::new();
    for case in &r.cases {
        let _ = writeln!(
            text,
            "{}  {}  {}",
            if case.passed { "PASS" } else { "FAIL" },
            case.name,
            case.failures.join(", ")
        );
    }
    let _ = write!(text, "{} passed   {} failed", r.passed, r.failed);
    Ok(V4Output::new(json!(r), text, r.failed > 0))
}

pub(crate) fn power(
    args: &V4Args,
    doc: &PartDoc,
    mesh: &SceneMesh,
) -> Result<CircuitPowerReport, String> {
    let d = declarations(doc)?.circuit;
    let battery = args
        .get("--battery")
        .or_else(|| d.as_ref()?.battery.as_deref())
        .unwrap_or("6S");
    let mut fields = battery.split_whitespace();
    let pack = match fields.next().unwrap_or("").to_ascii_uppercase().as_str() {
        "3S" => LipoPack::S3,
        "4S" => LipoPack::S4,
        "6S" => LipoPack::S6,
        "12S" => LipoPack::S12,
        _ => return Err(format!("invalid --battery {battery}")),
    };
    let capacity = match fields.next() {
        Some(s) => s
            .to_ascii_lowercase()
            .trim_end_matches("mah")
            .parse()
            .map_err(|_| "invalid capacity")?,
        None => 2200.,
    };
    if fields.next().is_some() {
        return Err("invalid battery declaration".into());
    }
    let amps = args.number(
        "--current-a",
        d.as_ref().and_then(|d| d.max_current_a).unwrap_or(12.),
    )?;
    let rds = d.and_then(|d| d.mosfet_rds_mohm).unwrap_or(12.) / 1000.;
    let spec = PowerBudgetSpec {
        battery: BatterySpec {
            pack,
            capacity_mah: args.number("--capacity-mah", capacity)?,
            internal_ohm: 0.038,
        },
        nominal_duty: 0.4,
        peak_duty: 1.,
        board_supply: "5V".into(),
        traces: vec![],
        components: vec![
            CircuitComponent::BuckRegulator {
                name: "buck".into(),
                input: BUS.into(),
                output: "5V".into(),
                volts: 5.,
                efficiency: 0.9,
            },
            CircuitComponent::MosfetSwitch {
                name: "drive_switch".into(),
                from: "drive".into(),
                to: "phase".into(),
                on: true,
                r_ds_on_ohm: rds,
                switching_s: 80e-9,
                frequency_hz: 20000.,
            },
            CircuitComponent::MotorLoad {
                name: "motor".into(),
                from: "phase".into(),
                to: GROUND.into(),
                amps,
                winding_ohm: 0.08,
            },
        ],
    };
    // Scene loading can substitute the demo board for missing assets. A power
    // budget must use the named PCB, so validate the input before that fallback.
    let [decl] = doc.boards.as_slice() else {
        return Err("#REF! circuit requires one KiCad board".into());
    };
    if !decl.path.to_string_lossy().starts_with("builtin:") {
        let path = doc
            .source_path
            .as_deref()
            .and_then(Path::parent)
            .unwrap_or(Path::new("."))
            .join(&decl.path);
        let path = if path.is_file() {
            path.as_path()
        } else {
            &decl.path
        };
        let raw = std::fs::read_to_string(path)
            .map_err(|e| format!("#REF! board {}: {e}", path.display()))?;
        parts_geom::parse_kicad_pcb(&raw)?;
    }
    let mut boards = parts_lang::load_doc_boards(doc, None);
    if boards.len() != 1 {
        return Err("#REF! circuit requires one KiCad board".into());
    }
    let (_, board, _) = boards.remove(0);
    let mut harness =
        parts_lang::evaluate_doc_harness(doc, mesh).ok_or("#REF! missing routed power wire")?;
    // Only the supply conductor belongs to this single-motor DC equivalent.
    // Leaving data wires dangling would give the MNA system floating nodes.
    if harness.wires.len() > 1 {
        harness.wires.retain(|w| {
            let label = format!("{} {}", w.spec.name, w.spec.to_label).to_ascii_lowercase();
            ["power", "vin", "vbat", "supply", "feed"]
                .iter()
                .any(|k| label.contains(k))
        });
    }
    let [wire] = harness.wires.as_mut_slice() else {
        return Err("#REF! expected one identifiable power feed".into());
    };
    wire.spec.from_label = BUS.into();
    wire.spec.to_label = "drive".into();
    analyze_mechatronic_power(&board, &harness, &spec)
}

pub(super) fn circuit(args: &V4Args, doc: &PartDoc, mesh: &SceneMesh) -> V4Result {
    let r = power(args, doc, mesh)?;
    let failed = r
        .diagnostics
        .iter()
        .any(|d| d.contains("#AMPACITY!") || d.contains("#POWER!"));
    let mut text = format!(
        "Bus {:.3} V   sag {:.3} V   peak {:.2} A   mission {:.2} min\n",
        r.bus_v, r.sag_v, r.peak_current_a, r.nominal_minutes
    );
    for (name, b) in &r.peak.branches {
        let _ = writeln!(
            text,
            "{name}   drop {:.4} V   heat {:.3} W",
            b.drop_v, b.heat_w
        );
    }
    text.push_str(&r.diagnostics.join("\n"));
    let mut data = json!(r);
    data["assumptions"] = json!({"pack_resistance_ohm":0.038,"duty":0.4,"winding_ohm":0.08,"return":"ideal","board_supply_v":5});
    data["passed"] = (!failed).into();
    Ok(V4Output::new(data, text, failed))
}

// Use the same joint frames and SI inertia integrals as the URDF exporter.
fn robot(doc: &PartDoc, mesh: &SceneMesh) -> Result<(ArticulatedTree, bool), String> {
    use parts_fab::UrdfJointType as Kind;
    let joints = crate::state::urdf_joints_for_doc(doc, &doc.title, mesh);
    let package = parts_fab::export_urdf(&doc.title, mesh, &joints, "meshes");
    let fixture = package.joints.iter().all(|j| j.joint_type == Kind::Fixed);
    let mut tree = ArticulatedTree {
        links: vec![],
        gravity: [0., 0., -9.81],
    };
    let mut pending = package.links;
    while !pending.is_empty() {
        let count = pending.len();
        pending.retain(|link| {
            let j = package
                .joints
                .iter()
                .find(|j| j.child_link == link.link_name);
            let parent = j.and_then(|j| tree.links.iter().position(|p| p.name == j.parent_link));
            if j.is_some() && parent.is_none() {
                return true;
            }
            let i = &link.inertia;
            let inertia = SpatialInertia {
                mass_kg: i.mass_kg,
                com_m: link.com_local_m,
                tensor: [
                    [i.ixx, i.ixy, i.ixz],
                    [i.ixy, i.iyy, i.iyz],
                    [i.ixz, i.iyz, i.izz],
                ],
            };
            let mut joint = JointModel::Fixed;
            let mut limits = None;
            let mut effort_limit = 1.;
            let mut offset_m = link.frame_world_m;
            if let Some(j) = j {
                offset_m = j.origin_xyz_m;
                let norm = j.axis_xyz.iter().map(|x| x * x).sum::<f64>().sqrt();
                let axis = j.axis_xyz.map(|x| x / norm);
                joint = match j.joint_type {
                    Kind::Revolute | Kind::Continuous => JointModel::Revolute(axis),
                    Kind::Prismatic => JointModel::Prismatic(axis),
                    Kind::Fixed => JointModel::Fixed,
                };
                if let Some(limit) = &j.limit {
                    limits = Some([limit.lower, limit.upper]);
                    effort_limit = limit.effort;
                }
            } else if fixture {
                joint = JointModel::Revolute([0., 0., 1.]);
            }
            tree.links.push(LinkBody {
                name: link.link_name.clone(),
                parent,
                offset_m,
                inertia,
                joint,
                limits,
                damping: 0.,
                friction: 0.,
                effort_limit,
            });
            false
        });
        if pending.len() == count {
            return Err("#REF! cyclic or disconnected joint graph".into());
        }
    }
    tree.validate()?;
    Ok((tree, fixture))
}

pub(super) fn sim(args: &V4Args, doc: &PartDoc, mesh: &SceneMesh) -> V4Result {
    let (tree, fixture) = robot(doc, mesh)?;
    let decl = declarations(doc)?.controller;
    let c = decl.as_ref();
    let dt_s = c.and_then(|c| c.dt_s).unwrap_or(0.001);
    let duration_s = args.number("--duration", c.and_then(|c| c.duration_s).unwrap_or(2.))?;
    let n = tree.dof();
    if duration_s / dt_s * (tree.links.len() as f64) > 5_000_000. {
        return Err("simulation exceeds five million link steps".into());
    }
    let mode = c.and_then(|c| c.mode.as_deref()).unwrap_or("pid");
    let mut gains = vec![];
    let mut target = vec![];
    let mut initial_q = vec![];
    for l in tree.moving() {
        let slide = matches!(l.joint, JointModel::Prismatic(_));
        let inertia = if slide {
            l.inertia.mass_kg
        } else {
            let a = l.joint.axis();
            let t = l.inertia.tensor;
            (0..3)
                .map(|i| a[i] * (0..3).map(|j| a[j] * t[i][j]).sum::<f64>())
                .sum()
        };
        // Nominal critical damping at 30 rad/s. Declared gains take precedence.
        gains.push(PidGains {
            kp: c.and_then(|c| c.kp).unwrap_or(900. * inertia),
            ki: c.and_then(|c| c.ki).unwrap_or(0.),
            kd: c.and_then(|c| c.kd).unwrap_or(60. * inertia),
        });
        let zero = l.limits.map_or(0., |[lo, hi]| 0_f64.clamp(lo, hi));
        initial_q.push(zero);
        let step = if slide { 0.005 } else { 0.25 };
        target.push(l.limits.map_or(step, |[lo, hi]| {
            if zero + step <= hi {
                zero + step
            } else {
                (lo + hi) / 2.
            }
        }));
    }
    let b = mesh.bounds;
    let [x, y, _] = b.min.to_array().map(|v| v as f64 * 0.001);
    let [u, v, _] = b.max.to_array().map(|v| v as f64 * 0.001);
    let mut config = ControllerConfig {
        mode: match mode {
            "pid" | "pid_joint" => ControlMode::PidJoint { target, gains },
            "foc" | "foc_torque" => ControlMode::FocTorque { iq_a: vec![1.; n] },
            _ => return Err(format!("unsupported controller mode {mode}")),
        },
        initial_q,
        initial_qd: vec![0.; n],
        dt_s,
        duration_s,
        ambient_c: 25.,
        motors: vec![
            MotorThermal {
                effort_per_amp: 0.1,
                winding_ohm: 0.08,
                thermal_k_per_w: 8.,
                heat_capacity_j_per_k: 20.
            };
            n
        ],
        support_polygon_m: vec![[x, y], [u, y], [u, v], [x, v]],
    };
    let r = run_closed_loop_simulation(&tree, &mut config)?;
    let mut fatigue = vec![];
    if let Some(h) = parts_lang::evaluate_doc_harness(doc, mesh) {
        for wire in &h.wires {
            let spec = HarnessFlexSpec {
                wire: wire.spec.name.clone(),
                joint: tree.moving().next().unwrap().name.clone(),
                cycles: 10000,
                strand_radius_mm: Some(0.05),
                sweep_radius_mm: f64::from(wire.spec.min_bend_radius_mm.max(1.)),
                ductility_coefficient: 0.5,
                ductility_exponent: -0.5,
            };
            fatigue.push(analyze_harness_flex_fatigue(&h, &spec)?);
        }
    }
    for (key, export) in [
        (
            "--export-mjcf",
            export_mujoco_mjcf as fn(&ArticulatedTree) -> Result<String, String>,
        ),
        ("--export-usd", export_isaac_usd),
        ("--export-sdf", export_ros2_sdf),
    ] {
        if args.get(key).is_some() {
            args.write(key, &export(&tree)?)?;
        }
    }
    let margin = r
        .steps
        .iter()
        .filter_map(|s| s.tip_margin_m)
        .min_by(f64::total_cmp);
    let mut text = format!(
        "ABA / {mode}   {n} axes   {} steps   stable {}   minimum ZMP margin {}",
        r.steps.len(),
        r.stable,
        margin.map_or("undefined".into(), |m| format!("{:.3} mm", 1000. * m))
    );
    if fixture {
        text.push_str("\nNo moving joints found. Using a rotary test fixture.")
    }
    for f in &fatigue {
        let _ = write!(
            text,
            "\n{}   {:.1}% fatigue damage at {} cycles   {}",
            f.wire,
            100. * f.damage_fraction,
            f.cycles,
            f.diagnostic.as_deref().unwrap_or("")
        );
    }
    let data = json!({"solver":"ABA","controller":mode,"duration_s":duration_s,"steps":r.steps.len(),"dof":n,
        "stable":r.stable,"min_tip_margin_m":margin,"final_state":r.final_state,"fatigue":fatigue,
        "assumptions":{"rotary_test_fixture":fixture,"support":"XY bounding rectangle","inferred_joints":doc.joints.is_empty(),
        "flex":"10000 cycles at first moving joint, 0.05 mm strand radius"}});
    Ok(V4Output::new(data, text, !r.stable))
}
