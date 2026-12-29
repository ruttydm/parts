use crate::corpus::{compile, design};
use parts_fab::*;
use parts_geom::*;
use parts_lang::*;
use parts_proof::{RigidTransform, run_scan_diff, sample_synthetic_scan};
use parts_sim::{MillingCutSpec, analyze_milling_cut};
use parts_view::{PrPackInput, generate_spatial_pr_html};
use std::time::Instant;

pub fn run() {
    let total = Instant::now();
    fn cohort(label: &str, n: usize, mut test: impl FnMut(usize)) {
        let start = Instant::now();
        for i in 0..n {
            test(i);
        }
        println!(
            "| {label} | {n}/{n} | {:.3} s |",
            start.elapsed().as_secs_f64()
        );
    }
    cohort("Mill, dexel and chatter", 10, mill);
    cohort("Swarf and turning", 10, multi_axis);
    cohort("Mold and fill", 10, mold);
    let mut worst = 0f32;
    cohort("STEP and ICP", 10, |i| worst = worst.max(round_trip(i)));
    println!("Max ICP RMS: {worst:.6} mm");
    cohort("Factory and spatial PR", 12, factory);
    cohort("Physics and optimization", 12, crate::physics::check);
    cohort("Exact B-rep", 8, exact);
    println!("Deep cohorts: {:.3} s", total.elapsed().as_secs_f64());
}

fn mill(i: usize) {
    let (doc, m) = compile(&design(5, i * 5));
    let options = CamOptions {
        setup_angles_deg: vec![[0., 0.], [90., 0.]],
        ..Default::default()
    };
    let p = plan_cnc_cam(&doc, &m, &options);
    assert!(p.gcode.contains("G0 A90.000 B0.000"));
    assert!(
        p.verification.gouge_free && p.verification.clamp_clear,
        "{:?}",
        p.verification
    );
    assert!(
        !p.dexel.stock_z.is_empty() && p.dexel.gouge_points.is_empty() && p.total_removed_cm3 > 0.
    );
    for token in ["G21", "G90", "M03", "G1 ", "M30"] {
        assert!(p.gcode.contains(token), "{token}");
    }
    assert!(!p.gcode.contains("NaN") && !p.gcode.contains("inf"));
    let op = p
        .operations
        .iter()
        .find(|op| op.kind == CamOpKind::AdaptivePocket)
        .unwrap();
    // Screen the planned rougher, then test a reduced axial engagement at
    // fixed RPM if the nominal cut is unstable. The NC output is unchanged.
    let spec = MillingCutSpec {
        tool_dia_mm: op.tool.diameter_mm,
        tool_stickout_mm: op.tool.flute_length_mm + 2.,
        rpm: op.rpm,
        feed_mm_min: op.feed_mm_min,
        flutes: op.tool.flutes,
        axial_doc_ap_mm: op.tool.doc_mm,
        radial_woc_ae_mm: op.tool.diameter_mm * op.tool.woc_ratio,
        wall_length_mm: Some(m.bounds.size().x),
        wall_height_mm: Some(m.bounds.size().z),
        wall_thickness_mm: Some((m.bounds.size().y - 10.) / 2.),
        ..Default::default()
    };
    let nominal = analyze_milling_cut(&spec);
    assert!(nominal.critical_ap_lim_mm > 0. && !nominal.stability_lobes.is_empty());
    let cut = if nominal.chatter_risk {
        assert_eq!(nominal.diagnostic.as_deref(), Some("#CHATTER!"));
        let depth = 0.8 * nominal.critical_ap_lim_mm;
        assert!(depth > 0.1 && depth < spec.axial_doc_ap_mm);
        println!(
            "{}: predicted chatter at {} mm, checking {:.3} mm",
            doc.title, spec.axial_doc_ap_mm, depth
        );
        analyze_milling_cut(&MillingCutSpec {
            axial_doc_ap_mm: depth,
            ..spec
        })
    } else {
        nominal
    };
    assert!(
        cut.spindle_power_kw > 0.
            && !cut.chatter_risk
            && cut.chatter_margin >= 1.
            && cut.diagnostic.is_none(),
        "{:?}",
        cut.diagnostic
    );
}

fn multi_axis(i: usize) {
    if i < 5 {
        let (_, m) = compile(&design(6, i * 11));
        let options = Cam5xOptions {
            strategy: FiveAxisStrategy::Swarf,
            post: if i.is_multiple_of(2) {
                TcpPost::Haas
            } else {
                TcpPost::Fanuc
            },
            ..Default::default()
        };
        let p = plan_5axis_cam(&m, &options).unwrap();
        assert!(
            p.gcode
                .contains(if i.is_multiple_of(2) { "G234" } else { "G43.4" })
        );
        assert!(p.points.iter().filter(|pt| pt.contact.is_some()).count() > 10);
        assert!(
            p.points
                .windows(2)
                .any(|w| w[0].rotary_deg != w[1].rotary_deg)
        );
        assert!(
            p.collisions.is_empty()
                && check_5axis_holder_collisions(&m, &p.points, &options.holder)
                    .unwrap()
                    .is_empty()
        );
    } else {
        let (_, m) = compile(&design(7, (i - 5) * 11));
        let p = plan_cnc_lathe(
            &m,
            &LatheOptions {
                post: CncPostProcessor::Fanuc,
                threads: vec![ThreadSpec::external_metric(16., 2., 16.)],
                ..Default::default()
            },
        )
        .unwrap();
        assert!(p.cycle_time_s > 0. && p.gcode.contains("G71 ") && p.gcode.contains("G76 "));
    }
}

fn mold(i: usize) {
    let (_, m) = compile(&design(9, i * 5 + i % 5));
    let spec = MoldBlockSpec {
        pull: Some(Vec3::Z),
        min_draft_deg: Some(1.5),
        ..Default::default()
    };
    let tool = compile_injection_mold(&m, &spec).unwrap();
    assert!(tool.core_block.watertight && tool.cavity_block.watertight);
    assert!(
        tool.audit.diagnostics.is_empty(),
        "{:?}",
        tool.audit.diagnostics
    );
    assert_eq!(tool.fill.fill_fraction, 1.);
    let fill = simulate_mold_fill(&m, &[tool.gate], spec.polymer, 0.8, tool.parting.pull).unwrap();
    assert_eq!(fill.fill_fraction, 1.);
    assert!(fill.fill_time_s > 0. && !fill.positions.is_empty());
}

fn analytic(source: &str) -> Vec<BRepSolid> {
    let program = ast::parse_program(source, false).unwrap();
    eval::eval_program(&program, &Default::default(), None)
        .unwrap()
        .solids
}
fn round_trip(i: usize) -> f32 {
    let source = design(1, i * 5);
    let (_, m) = compile(&source);
    let solids = analytic(&source);
    for text in [
        brep_to_step_string(&solids, "pillow").unwrap(),
        brep_to_ap242_string(&solids, &[], &[], &[], "pillow").unwrap(),
    ] {
        let imported = load_universal_step_bytes(text.as_bytes(), "pillow").unwrap();
        assert!(imported.watertight && imported.bounds.size().sub(m.bounds.size()).len() < 0.05);
        let features = inspect_step_features(&imported);
        assert!(features.bores > 0);
        let out = decompile_step_features(
            &features,
            &DecompileOptions {
                bounds: Some(imported.bounds),
                ..Default::default()
            },
        );
        let (_, rebuilt) = compile(&out.source);
        assert!(
            rebuilt
                .faces
                .iter()
                .any(|f| f.diameter_mm().is_some_and(|d| (d - 22.2).abs() < 0.05)),
            "{}",
            out.source
        );
        assert!(
            rebuilt.watertight && rebuilt.bounds.size().sub(m.bounds.size()).len() < 0.05,
            "{}",
            out.source
        );
    }
    let scan = sample_synthetic_scan(
        &m,
        RigidTransform::from_axis_angle(Vec3::Z, 0.01, Vec3::new(0.2, -0.1, 0.3)),
        [1.; 3],
        0.005,
        i as u64,
    );
    let r = run_scan_diff(&m, &scan, &Default::default());
    assert!(
        r.passed && r.iterations > 0 && !r.points.is_empty() && r.rms_mm < 0.05,
        "{} {:?}",
        r.rms_mm,
        r.diagnostics
    );
    r.rms_mm
}

fn factory(i: usize) {
    let source = design([0, 2, 5, 15][i % 4], i * 4 + 1);
    let (doc, base) = compile(&source);
    let (edited, head) = compile(
        &rewrite_param_in_source(&source, "span", doc.current_params()["span"] + 1.).unwrap(),
    );
    let quote = |doc: &PartDoc, mesh: &SceneMesh| {
        let qty = [1, 10, 100, 1000, 10000];
        let r = compile_factory_economics(doc, mesh, &qty, None);
        assert_eq!(r.batch_curve.iter().map(|p| p.qty).collect::<Vec<_>>(), qty);
        assert!(
            r.batch_curve
                .windows(2)
                .all(|p| p[0].unit_cost_eur > p[1].unit_cost_eur && p[1].unit_cost_eur > 0.),
            "{:?}",
            r.batch_curve
                .iter()
                .map(|p| p.unit_cost_eur)
                .collect::<Vec<_>>()
        );
        r.batch_curve[2].unit_cost_eur as f32
    };
    let (html, r) = generate_spatial_pr_html(&PrPackInput {
        title: doc.title.clone(),
        base_ref: "create".into(),
        head_ref: "edit".into(),
        diff: compute_spatial_diff(&head, &base),
        mass_before_g: base.total_mass_g,
        mass_after_g: head.total_mass_g,
        cost_before_eur: quote(&doc, &base),
        cost_after_eur: quote(&edited, &head),
        base_mesh: base,
        head_mesh: head,
        check_deltas: vec![],
        param_deltas: vec![],
        existing_pins: vec![],
    });
    assert!(r.base_triangles > 0 && r.head_triangles > 0 && r.mass_delta_g > 0.);
    assert_eq!(html.len(), r.html_bytes);
    assert!(
        html.contains("id=\"review-data\"")
            && html.contains("vertices")
            && html.contains("<canvas")
    );
    for token in ["https://", "http://", "<script src", "<link ", "fetch("] {
        assert!(!html.contains(token));
    }
}

fn exact(i: usize) {
    let source = design(18, 5 * i + 2);
    let stock = analytic(&source).remove(0);
    let hole = translate(&cylinder_solid(8., 16., "cutter").unwrap(), 0., 0., -2.);
    let cut = exact_brep_boolean(&stock, &hole, BooleanOp::Subtract, "port").unwrap();
    assert!(cut.watertight && cut.solid.validate_topology().valid);
    let dims = stock.bounds().size();
    let expected = (dims.x * dims.y - 16. * std::f32::consts::PI) * dims.z;
    assert!((cut.volume_mm3 / expected - 1.).abs() < 0.01);
    let shell = exact_shell_solid(
        &stock,
        &ShellSpec {
            thickness_mm: 1.5,
            open_faces: vec!["top".into()],
            outward: false,
        },
        "cup",
    )
    .unwrap();
    assert!(shell.mesh.watertight && shell.solid.validate_topology().valid);
    let radii = stock
        .edges
        .iter()
        .filter(|e| e.start == 0 || e.end == 0)
        .map(|e| EdgeFilletSpec {
            edge_id: e.id,
            radius: RadiusLaw::CubicHermite(1., 2.),
        })
        .collect::<Vec<_>>();
    let f = exact_multi_edge_fillet(&stock, &radii, "corner").unwrap();
    assert!(f.watertight && f.patches.len() == 3 && f.max_tangency_err_deg < 0.01);
    let draft = apply_draft_angles(
        &stock,
        &DraftSpec {
            pull_dir: Vec3::Z,
            z_neutral: 0.,
            deg: 3.,
        },
        "cover",
    )
    .unwrap();
    assert!(
        draft.validate_topology().valid
            && audit_draft_angles(&draft.tessellate(0.05), Vec3::Z, 2.).passes()
    );
}
