use crate::corpus::{compile, design};
use parts_geom::{SceneMesh, Vec3, parse_kicad_pcb, sample_foc_controller_kicad_pcb};
use parts_lang::{PartDoc, build_scene_for_doc, evaluate_doc_harness, parse_v4_declarations};
use parts_sim::*;
use parts_view::*;

pub fn check(i: usize) {
    let source = design([15, 4, 17, 12, 13, 18][i / 2], [31, 46][i % 2]);
    let (doc, m) = compile(&source);
    match i / 2 {
        0 => {
            let r = solve_h8_mesh_fea(
                &doc,
                &m,
                &FeaConfig {
                    target_voxels_longest: 10,
                    load_n: 2.,
                    ..Default::default()
                },
            );
            assert!(
                r.passed
                    && r.element_count > 0
                    && r.pcg_iterations > 0
                    && r.max_deflection_mm > 0.
                    && r.peak_von_mises_mpa > 0.,
                "{} {}",
                r.provenance,
                r.residual
            );
            let f = solve_mesh_modal_vibration(&m, 2100., 1.27, 1.);
            assert!(f.passed && f.fundamental_hz.is_finite() && f.fundamental_hz > 1.);
        }
        1 => optimize(&doc),
        2 => {
            let amps = parse_v4_declarations(&source)
                .circuit
                .unwrap()
                .max_current_a
                .unwrap();
            let r = power(&doc, &m, amps);
            assert!(r.diagnostics.is_empty(), "{:?}", r.diagnostics);
            assert!(
                r.bus_v > 20.
                    && r.bus_v < 22.2
                    && r.peak_current_a >= amps
                    && r.nominal_minutes > r.peak_minutes
            );
        }
        3 => dynamics(&m),
        4 => {
            let blade = PropellerBladeSpec {
                rpm: 30000.,
                blade_count: 5,
                radius_mm: m.bounds.size().x,
                ..Default::default()
            };
            let aero = analyze_fsi_aero(&m, &Default::default(), &blade).unwrap();
            assert!(
                aero.thrust_n > 0.
                    && aero.tip_deflection_mm > 0.
                    && aero.pressure_drag_coefficient > 0.
            );
            let s = AcousticSourceSpec {
                origin: Vec3::new(-35., 0., 1.5),
                rpm: blade.rpm,
                blade_count: blade.blade_count,
                ..Default::default()
            };
            let sound = analyze_acoustics_fdtd(&m, &s).unwrap();
            assert!(
                sound.peak_spl_dba_1m.is_finite()
                    && sound.probe_pressure_pa.iter().any(|a| a.abs() > 1e-6)
            );
            assert_eq!(
                sound.blade_pass_hz,
                blade.rpm * blade.blade_count as f32 / 60.
            );
        }
        5 => {
            let v = parse_v4_declarations(&source);
            let sensor = &v.optics[0];
            let antenna = &v.rf[0];
            let vec3 = |v: [f64; 3]| Vec3::from_array(v.map(|x| x as f32));
            let view = analyze_optics(
                &m,
                &OpticalSensorSpec::CameraFov {
                    origin: vec3(sensor.origin_mm.unwrap()),
                    axis: vec3(sensor.dir.unwrap()),
                    fov_deg: sensor.fov_h_deg.unwrap() as f32,
                    samples: 256,
                },
            )
            .unwrap();
            assert_eq!((view.occluded_percent, view.diagnostic), (0., None));
            let radio = analyze_rf_keepout(
                &m,
                &RfAntennaSpec {
                    feed: vec3(antenna.origin_mm.unwrap()),
                    frequency_ghz: antenna.freq_ghz.unwrap() as f32,
                    samples: 256,
                    ..Default::default()
                },
            )
            .unwrap();
            assert_eq!((radio.sky_view_percent, radio.diagnostic), (100., None));
        }
        _ => unreachable!(),
    }
}

// Bending at the hinge web. Evaluate actual rebuilt masses with the rectangular
// section modulus b*t²/6 under a 10 N mm moment and a 20 MPa allowable.
fn optimize(doc: &PartDoc) {
    let initial = doc.current_params()["span"];
    let bounds = ParamBound {
        name: "span".into(),
        label: "Width".into(),
        initial,
        min: initial - 1.,
        max: initial + 2.,
        step: 1.,
        unit: "mm".into(),
    };
    let result = solve_parametric_design(
        &[bounds],
        &SolveConfig {
            max_evaluations: 8,
            ..Default::default()
        },
        |x| {
            let m = build_scene_for_doc(doc, &[("span".to_owned(), x[0])].into(), 0.).unwrap();
            let t = m
                .vertices
                .iter()
                .filter(|v| v.pos[0].abs() <= 1.01 && v.pos[1] > 0.)
                .map(|v| v.pos[1])
                .reduce(f32::min)
                .unwrap();
            let sf = 20. * m.bounds.size().z * t * t / 60.;
            let pass = sf >= 1.;
            DesignEvaluation {
                params: x.to_vec(),
                mass_g: m.total_mass_g,
                est_cost_eur: 0.03 * m.total_mass_g,
                min_sf: sf,
                peak_temp_c: None,
                modal_f1_hz: None,
                constraints: vec![ConstraintMargin {
                    code: "bending".into(),
                    name: "web safety".into(),
                    measured: sf,
                    limit: 1.,
                    margin: sf - 1.,
                    passed: pass,
                }],
                all_passed: pass,
                violation_l2: (1. - sf).max(0.),
                gradients_obj: None,
            }
        },
    );
    assert!(
        result.converged
            && result.best.mass_g < result.initial.mass_g
            && result.pareto_frontier.len() >= 2,
        "{}",
        result.summary
    );
    assert!(
        result
            .pareto_frontier
            .iter()
            .all(|p| p.all_passed && p.min_sf >= 1.)
    );
}

pub fn power(doc: &PartDoc, m: &SceneMesh, amps: f64) -> CircuitPowerReport {
    let board = parse_kicad_pcb(&sample_foc_controller_kicad_pcb()).unwrap();
    let mut harness = evaluate_doc_harness(doc, m).unwrap();
    assert_eq!(harness.wires.len(), 1);
    let feed = &mut harness.wires[0];
    assert!(feed.cut_length_mm > 0.);
    feed.spec.from_label = BUS.into();
    let spec = PowerBudgetSpec {
        battery: BatterySpec {
            pack: LipoPack::S6,
            capacity_mah: 2200.,
            internal_ohm: 0.038,
        },
        nominal_duty: 0.4,
        peak_duty: 1.,
        board_supply: BUS.into(),
        components: vec![CircuitComponent::MotorLoad {
            name: "drive".into(),
            from: feed.spec.to_label.clone(),
            to: GROUND.into(),
            amps,
            winding_ohm: 0.08,
        }],
        traces: vec![TraceSpec {
            net: "PHASE_A".into(),
            branch: "drive".into(),
            width_mm: 6.,
            thickness_um: 70.,
            rise_c: 20.,
            internal: false,
        }],
    };
    analyze_mechatronic_power(&board, &harness, &spec).unwrap()
}

// Treat the moving actuator as an equivalent rigid cuboid about its shaft.
fn dynamics(m: &SceneMesh) {
    let [x, y, z] = m.bounds.size().to_array().map(|a| a as f64 / 1000.);
    let mass = m.total_mass_g as f64 / 1000.;
    let inertia = |a: f64, b: f64| mass * (a * a + b * b) / 12.;
    let tree = ArticulatedTree {
        gravity: [0., 0., -9.81],
        links: vec![LinkBody {
            name: m.name.clone(),
            parent: None,
            offset_m: [0.; 3],
            joint: JointModel::Revolute([0., 0., 1.]),
            inertia: SpatialInertia {
                mass_kg: mass,
                com_m: [0.; 3],
                tensor: [
                    [inertia(y, z), 0., 0.],
                    [0., inertia(x, z), 0.],
                    [0., 0., inertia(x, y)],
                ],
            },
            limits: None,
            damping: 0.,
            friction: 0.,
            effort_limit: 1.,
        }],
    };
    let acceleration = aba_forward_dynamics(&tree, &[0.], &[0.], &[0.1]).unwrap();
    assert!((acceleration[0] * inertia(x, y) - 0.1).abs() < 1e-9);
}
