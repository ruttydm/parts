#![forbid(unsafe_code)]
//! Offline integration checks for the ten Frontiers fixtures.
use parts_cli::multiphysics::{build_cht_config, run_magnetics};
use parts_fab::{
    Cam5xOptions, LatheOptions, MoldBlockSpec, MoldPolymer, compile_injection_mold, plan_5axis_cam,
    plan_cnc_lathe,
};
use parts_geom::{BRepAssembly, SceneMesh, Vec3, check_pcb_creepage, parse_kicad_pcb};
use parts_lang::{
    PartDoc, V4Declarations, build_scene, compile_factory_economics, evaluate_doc_harness,
    parse_parts, parse_v4_declarations,
};
use parts_sim::{
    BUS, BatterySpec, CircuitComponent, GROUND, HarnessFlexSpec, LipoPack, PowerBudgetSpec,
    analyze_harness_flex_fatigue, analyze_mechatronic_power, solve_conjugate_heat_transfer_on_mesh,
    solve_dc_mna,
};
use parts_view::{
    HeadlessRenderOpts,
    physics_v2::{
        AcousticSourceSpec, AeroFluidSpec, OpticalMaterial, OpticalSensorSpec, PropellerBladeSpec,
        RfAntennaSpec, analyze_acoustics_fdtd, analyze_fsi_aero, analyze_optics,
        analyze_rf_keepout,
    },
    render_mesh_png,
};
use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
};

fn path(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../samples/frontiers")
        .join(name)
        .with_extension("parts")
}

fn load(name: &str) -> (PartDoc, SceneMesh, V4Declarations) {
    let path = path(name);
    let source = fs::read_to_string(&path).unwrap();
    let doc = parse_parts(&source, Some(&path)).unwrap();
    assert!(doc.unit_errors.is_empty(), "{name}: {:?}", doc.unit_errors);
    assert!(doc.ref_errors.is_empty(), "{name}: {:?}", doc.ref_errors);
    let decl = parse_v4_declarations(&source);
    assert!(decl.errors.is_empty(), "{name}: {:?}", decl.errors);
    let mesh = build_scene(&doc).unwrap();
    (doc, mesh, decl)
}

// The core AST parser takes geometry without project imports. All project
// declarations in this gallery are single-line. The full scene is built above.
fn geometry(doc: &PartDoc) -> Vec<parts_geom::BRepSolid> {
    let core = doc
        .source
        .lines()
        .filter(|s| {
            ![
                "part \"",
                "use ",
                "cam ",
                "board ",
                "route wire ",
                "lattice ",
            ]
            .iter()
            .any(|k| s.starts_with(k))
        })
        .collect::<Vec<_>>()
        .join("\n");
    let program = parts_lang::ast::parse_program(&core, false).unwrap();
    parts_lang::eval::eval_program(&program, &Default::default(), doc.source_path.as_deref())
        .unwrap()
        .solids
}

fn verify(name: &str) {
    let (doc, m, d) = load(name);
    println!("{name}: {} parts, {:.2} g", m.parts.len(), m.total_mass_g);
    assert!(m.watertight && m.total_mass_g.is_finite() && m.total_mass_g > 0.);
    for p in &m.parts {
        assert!(
            p.watertight && p.volume_mm3.is_finite() && p.volume_mm3 > 0.,
            "{name}: {}",
            p.name
        );
    }
    assert!(
        m.vertices
            .iter()
            .all(|v| v.pos.iter().chain(&v.normal).all(|c| c.is_finite()))
    );
    assert!(!m.indices.is_empty() && m.indices.len().is_multiple_of(3));
    manifold(&m);
    for lat in &doc.lattices {
        assert!(m.face_by_path(&format!("{}.tpms", lat.target)).is_some());
    }
    let solids = geometry(&doc);
    assert!(!solids.is_empty());
    for solid in &solids {
        let t = solid.validate_topology();
        assert!(
            t.valid && t.watertight && t.open_edges == 0 && t.non_manifold_edges == 0,
            "{name}: {} {t:?}",
            solid.name
        );
    }
    let factory = compile_factory_economics(&doc, &m, &[], None);
    assert!(
        factory.diagnostics.is_empty(),
        "{name} {:?}",
        factory.diagnostics
    );
    assert_eq!(
        factory
            .batch_curve
            .iter()
            .map(|b| b.qty)
            .collect::<Vec<_>>(),
        [1, 10, 100]
    );
    assert!(
        factory
            .batch_curve
            .iter()
            .all(|p| p.unit_cost_eur.is_finite() && p.unit_cost_eur > 0. && !p.parts.is_empty())
    );
    verify_png(&m);
    if matches!(name, "cubesat-3u" | "arc-stirling-core" | "abyss-pod") {
        optics(name, &m, &d);
    }
    if matches!(name, "exo-actuator" | "vtol-fan-pod" | "ion-thruster") {
        power(name, &doc, &m, &d);
    }
    if matches!(name, "exo-actuator" | "dexterous-hand") {
        assert!(d.controller.is_some());
        control(name, if name == "exo-actuator" { 1 } else { 14 });
    }
    machining(name, &doc, &m, &solids);
    if matches!(
        name,
        "aerospike-thruster" | "tokamak-sector" | "arc-stirling-core"
    ) {
        assert_eq!(doc.heat_sources.len(), 1);
        let cfg = build_cht_config(&doc, &m, &doc.current_params());
        let r = solve_conjugate_heat_transfer_on_mesh(&cfg, &m);
        println!("{name} {}", r.summary);
        let limit = doc
            .must_rules
            .iter()
            .find_map(|r| {
                r.raw
                    .split_once(" below ")
                    .map(|(_, x)| x.trim_end_matches(" C").parse::<f64>().unwrap())
            })
            .unwrap();
        assert!(r.passed && r.max_soc_c < limit && r.fvm_vs_analytical_error_pct < 5.);
    }
    if name == "tokamak-sector" {
        solenoid(&doc, &m);
    }
    if name == "lunar-wheel" {
        let suite = parts_proof::parse_parttest(
            &fs::read_to_string(path(name).with_extension("parttest")).unwrap(),
        )
        .unwrap();
        assert_eq!(suite.target, path(name).file_name().unwrap());
        assert_eq!(suite.temperatures_c, [-100., 20., 100.]);
        assert_eq!(suite.sweeps[0].name, "cleat_h");
        assert_eq!(doc.lattices.len(), 4);
    }
    if name == "dexterous-hand" {
        fingertip(&doc, &m, &d);
    }
    if name == "vtol-fan-pod" {
        fan(&m);
    }
}
macro_rules! gallery {
    ($($case:ident),*) => {
        $(
            #[test]
            fn $case() {
                verify(&stringify!($case).replace('_', "-"));
            }
        )*
    };
}
gallery!(
    aerospike_thruster,
    tokamak_sector,
    ion_thruster,
    exo_actuator,
    lunar_wheel,
    cubesat_3u,
    vtol_fan_pod,
    abyss_pod,
    dexterous_hand,
    arc_stirling_core
);

// The tessellator splits vertices at face seams. Weld in micrometres
// within each instance, so two touching parts cannot hide an open edge.
fn manifold(m: &SceneMesh) {
    let mut edges = std::collections::HashMap::new();
    for tri in m.indices.as_chunks::<3>().0 {
        let vs = tri.map(|i| m.vertices[i as usize]);
        assert!(vs.iter().all(|v| v.part_id == vs[0].part_id));
        let [a, b, c] = vs.map(|v| v.pos.map(|x| (x * 1000.).round() as i32));
        for (u, v) in [(a, b), (b, c), (c, a)] {
            if u != v {
                *edges
                    .entry((vs[0].part_id, u.min(v), u.max(v)))
                    .or_insert(0_u32) += 1;
            }
        }
    }
    assert!(!edges.is_empty());
    let open = edges.values().filter(|&&c| c == 1).count();
    let non_manifold = edges.values().filter(|&&c| c > 2).count();
    assert_eq!((open, non_manifold), (0, 0), "{}", m.name);
}

fn optics(name: &str, m: &SceneMesh, d: &V4Declarations) {
    let v = |p: [f64; 3]| Vec3::from_array(p.map(|x| x as f32));
    let s = &d.optics[0];
    let origin = v(s.origin_mm.unwrap());
    let axis = v(s.dir.unwrap());
    let fov_deg = s.fov_h_deg.unwrap() as f32;
    let samples = 512;
    let spec = match s.kind.as_deref() {
        Some("camera") => OpticalSensorSpec::CameraFov {
            origin,
            axis,
            fov_deg,
            samples,
        },
        Some("led_light_pipe") => {
            let p = m.parts.iter().find(|p| p.name == s.name).unwrap();
            assert_eq!(p.material, "PMMA");
            OpticalSensorSpec::LedLightPipe {
                origin,
                axis,
                fov_deg,
                samples,
                pipe_part_id: p.part_id,
                material: OpticalMaterial::PmmaAcrylic,
                exit_face: None,
            }
        }
        other => panic!("unsupported sensor {other:?}"),
    };
    let r = analyze_optics(m, &spec).unwrap();
    assert_eq!(r.diagnostic, None);
    assert_eq!(r.occluded_percent, 0.);
    assert!(r.transmission_percent > 90.);
    match name {
        "arc-stirling-core" => assert!(r.tir_count > 0),
        "abyss-pod" => assert!(r.transmission_percent < 100.),
        "cubesat-3u" => {
            let rails: Vec<_> = m
                .parts
                .iter()
                .filter(|p| p.name.starts_with("rail_"))
                .collect();
            assert_eq!(rails.len(), 4);
            let mut envelope = parts_geom::Aabb::EMPTY;
            for rail in rails {
                envelope.include_aabb(rail.bounds);
            }
            assert_eq!(envelope.size().to_array(), [100., 100., 340.]);
            let a = &d.rf[0];
            let spec = RfAntennaSpec {
                feed: v(a.origin_mm.unwrap()),
                frequency_ghz: a.freq_ghz.unwrap() as f32,
                ..Default::default()
            };
            assert_eq!(spec.frequency_ghz, 2.4);
            let rf = analyze_rf_keepout(m, &spec).unwrap();
            assert_eq!(rf.diagnostic, None);
            assert!(
                rf.sky_view_percent > 99. && rf.reactive_radius_mm <= a.keepout_mm.unwrap() as f32
            );
            // Negative controls move the feed into the metal baffle and turn the camera inward.
            let blocked = analyze_rf_keepout(
                m,
                &RfAntennaSpec {
                    feed: origin,
                    ..spec
                },
            )
            .unwrap();
            assert_eq!(blocked.diagnostic, Some("#RF_BLOCKED!"));
            let clipped = analyze_optics(
                m,
                &OpticalSensorSpec::CameraFov {
                    origin,
                    axis: Vec3::X,
                    fov_deg,
                    samples,
                },
            )
            .unwrap();
            assert_eq!(clipped.diagnostic, Some("#FOV_CLIP!"));
        }
        _ => unreachable!(),
    }
}

fn power(name: &str, doc: &PartDoc, m: &SceneMesh, d: &V4Declarations) {
    let c = d.circuit.as_ref().unwrap();
    let pcb = path(name).parent().unwrap().join(&doc.boards[0].path);
    let board = parse_kicad_pcb(&fs::read_to_string(pcb).unwrap()).unwrap();
    let mut h = evaluate_doc_harness(doc, m).unwrap();
    assert!(h.all_ok && h.wires.len() == 1);
    let feed = &mut h.wires[0].spec;
    feed.from_label = BUS.into();
    let load = feed.to_label.clone();
    let volts = c.bus_v.unwrap();
    let amps = c.max_current_a.unwrap();
    let (pack, capacity_mah) = match c.battery.as_deref() {
        Some("6S 3000mAh") => (LipoPack::S6, 3000.),
        Some("12S 8000mAh") => (LipoPack::S12, 8000.),
        Some("12S 5000mAh") => (LipoPack::S12, 5000.),
        other => panic!("unexpected pack {other:?}"),
    };
    let battery = BatterySpec {
        pack,
        capacity_mah,
        internal_ohm: 0.038,
    };
    // Isolated converter output. The LiPo solver only models the input pack.
    let demand = if name == "ion-thruster" {
        assert_eq!(volts, 300.);
        let clearance = check_pcb_creepage(&board, 8.);
        assert!(clearance.checked_pairs > 0 && clearance.passed);
        let violation = check_pcb_creepage(&board, clearance.min_measured_mm + 1.);
        assert!(!violation.passed && violation.diagnostic.unwrap().contains("#CREEPAGE!"));
        let discharge = solve_dc_mna(&[
            CircuitComponent::VoltageSource {
                name: "PPU".into(),
                from: "HV".into(),
                to: GROUND.into(),
                volts,
            },
            CircuitComponent::Resistor {
                name: "channel".into(),
                from: "HV".into(),
                to: GROUND.into(),
                ohms: volts / amps,
            },
        ])
        .unwrap();
        assert!((discharge.branches["channel"].current_a - amps).abs() < 1e-6);
        CircuitComponent::ConstantPower {
            name: "converter".into(),
            from: "phase".into(),
            to: GROUND.into(),
            watts: volts * amps / 0.9,
        }
    } else {
        assert!((volts - battery.nominal_v()).abs() < 1e-5);
        CircuitComponent::MotorLoad {
            name: "drive".into(),
            from: "phase".into(),
            to: GROUND.into(),
            amps,
            winding_ohm: 0.08,
        }
    };
    let r = analyze_mechatronic_power(
        &board,
        &h,
        &PowerBudgetSpec {
            battery,
            components: vec![
                CircuitComponent::MosfetSwitch {
                    name: "bridge".into(),
                    from: load.clone(),
                    to: "phase".into(),
                    on: true,
                    r_ds_on_ohm: c.mosfet_rds_mohm.unwrap() / 1000.,
                    switching_s: 80e-9,
                    frequency_hz: 20000.,
                },
                demand,
            ],
            board_supply: load,
            traces: vec![],
            nominal_duty: 0.4,
            peak_duty: 1.,
        },
    )
    .unwrap();
    assert!(r.bus_v > 0. && r.bus_v < battery.nominal_v());
    assert!(
        r.diagnostics
            .iter()
            .all(|s| s == "#APPROX! no board trace dimensions supplied"),
        "{:?}",
        r.diagnostics
    );
    assert!(
        r.ampacity
            .iter()
            .any(|a| a.current_a > 0. && a.current_a < a.limit_a)
    );
}

fn control(name: &str, dof: usize) {
    let output = Command::new(env!("CARGO_BIN_EXE_parts"))
        .arg("sim")
        .arg(path(name))
        .arg("--json")
        .output()
        .unwrap();
    let r: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert!(output.status.success(), "{r}");
    assert_eq!(r["solver"], "ABA");
    assert_eq!(r["dof"], dof);
    assert_eq!(r["controller"], "pid");
    assert!(r["fatigue"][0]["damage_fraction"].as_f64().unwrap() < 1.);
    assert!(
        r["final_state"]["q"]
            .as_array()
            .unwrap()
            .iter()
            .any(|q| q.as_f64().unwrap().abs() > 0.01)
    );
}

fn verify_png(m: &SceneMesh) {
    let png = render_mesh_png(
        m,
        &HeadlessRenderOpts {
            width: 384,
            height: 256,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n") && png.len() > 4096);
    let mut reader = png::Decoder::new(std::io::Cursor::new(png))
        .read_info()
        .unwrap();
    let mut buf = vec![0; reader.output_buffer_size().unwrap()];
    let info = reader.next_frame(&mut buf).unwrap();
    assert_eq!((info.width, info.height), (384, 256));
    assert!(
        buf[..info.buffer_size()]
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|p| p[0].abs_diff(p[2]) > 30)
            .count()
            > 150
    );
}

fn machining(name: &str, doc: &PartDoc, m: &SceneMesh, solids: &[parts_geom::BRepSolid]) {
    let id = |name: &str| m.parts.iter().find(|p| p.name == name).unwrap().part_id;
    if let Some(target) = match name {
        "aerospike-thruster" => Some("injector"),
        "exo-actuator" => Some("arm"),
        "lunar-wheel" => Some("rocker"),
        _ => None,
    } {
        assert!(doc.cam_setup.is_some());
        let tool = plan_5axis_cam(
            m,
            &Cam5xOptions {
                part_id: Some(id(target)),
                stepover_mm: 4.,
                ..Default::default()
            },
        )
        .unwrap();
        assert!(
            !tool.points.is_empty() && tool.collisions.is_empty(),
            "{name}: {} collisions",
            tool.collisions.len()
        );
    }
    if let Some(target) = match name {
        "cubesat-3u" => Some("yaw"),
        "arc-stirling-core" => Some("displacer"),
        _ => None,
    } {
        let solid = solids.iter().find(|s| s.name == target).unwrap();
        let blank = BRepAssembly::to_scene_mesh(target, std::slice::from_ref(solid), 0.06);
        let turn = plan_cnc_lathe(&blank, &LatheOptions::default()).unwrap();
        assert!(turn.cycle_time_s > 0. && turn.gcode.contains("G71"));
    }
}

fn solenoid(doc: &PartDoc, m: &SceneMesh) {
    let mag = run_magnetics(doc, &doc.current_params());
    assert!(mag.passed && mag.hall_trigger_5mt_mm > 0.);
    // Superpose 24 circular turns at 1 A. Compare with the continuous
    // finite-solenoid solution at the winding centre, all dimensions in SI.
    let params = doc.current_params();
    let pitch = f64::from(params["pitch"]) * 1e-3;
    let radius = f64::from(params["winding_r"]) * 1e-3;
    let mu0 = 4e-7 * std::f64::consts::PI;
    let length = 24. * pitch;
    let winding = m
        .parts
        .iter()
        .find(|p| p.name == "central_winding")
        .unwrap();
    assert!((f64::from(winding.bounds.size().z) - 3. - length * 1000.).abs() < 0.1);
    let field: f64 = (0..24)
        .map(|turn| {
            let dz = (f64::from(turn) - 11.5) * pitch;
            mu0 * radius.powi(2) / (2. * (radius * radius + dz * dz).powf(1.5))
        })
        .sum();
    let reference = mu0 * 24. / length.hypot(2. * radius);
    assert!(field > 0.00019 && (field / reference - 1.).abs() < 0.001);
}

fn fingertip(doc: &PartDoc, m: &SceneMesh, d: &V4Declarations) {
    let harness = evaluate_doc_harness(doc, m).unwrap();
    assert!(harness.all_ok);
    let flex = analyze_harness_flex_fatigue(
        &harness,
        &HarnessFlexSpec {
            wire: "tendon".into(),
            joint: "middle_mcp_axis".into(),
            cycles: 10000,
            strand_radius_mm: Some(0.05),
            sweep_radius_mm: 16.,
            ductility_coefficient: 0.5,
            ductility_exponent: -0.5,
        },
    )
    .unwrap();
    assert!(flex.diagnostic.is_none() && flex.damage_fraction < 1.);
    let mold = d.mold.as_ref().unwrap();
    assert_eq!(mold.polymer.as_deref(), Some("TPU"));
    let tool = compile_injection_mold(
        m,
        &MoldBlockSpec {
            part_id: Some(
                m.parts
                    .iter()
                    .find(|p| p.name == "middle_pad_0")
                    .unwrap()
                    .part_id,
            ),
            pull: Some(Vec3::Z),
            polymer: MoldPolymer::TPU,
            min_draft_deg: Some(mold.min_draft_deg.unwrap() as f32),
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        tool.audit.diagnostics.is_empty(),
        "{:?}",
        tool.audit.diagnostics
    );
    assert!(tool.fill.fill_fraction > 0.99);
}

fn fan(m: &SceneMesh) {
    let blade = PropellerBladeSpec {
        rpm: 4200.,
        blade_count: 9,
        radius_mm: 105.,
        chord_mm: 21.,
        pitch_deg: 19.,
        young_gpa: 110.,
        density_kg_m3: 4430.,
        ..Default::default()
    };
    let r = analyze_fsi_aero(m, &AeroFluidSpec::default(), &blade).unwrap();
    assert!(
        r.diagnostic.is_none() && r.thrust_n > 0. && r.flutter_margin > 0.,
        "{r:?}"
    );
    let tone = analyze_acoustics_fdtd(
        m,
        &AcousticSourceSpec {
            origin: Vec3::new(0., 60., 30.),
            blade_count: blade.blade_count,
            rpm: blade.rpm,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(tone.peak_spl_dba_1m.is_finite() && (tone.blade_pass_hz - 630.).abs() < 0.01);
}
