#![forbid(unsafe_code)]
use CamMoveKind::*;
use CamOpKind::*;
use CncPostProcessor::*;
use parts_fab::*;
use parts_geom::SceneMesh;
use parts_lang::{PartDoc, build_scene_for_doc, parse_parts};

fn bracket() -> (PartDoc, SceneMesh) {
    let doc = parse_parts(include_str!("../../../samples/servo-bracket.parts"), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
    (doc, mesh)
}

fn check_nc(p: &CamProgram) {
    let nc = &p.gcode;
    for word in [
        "G90 G94 G17 G21",
        "G54",
        " M03",
        "M08",
        "M09",
        "M30",
        "G3 ",
        "G1 ",
        "G0 ",
    ] {
        assert!(nc.contains(word), "{word} missing from {:?}", p.post);
    }
    for line in nc.lines() {
        if line.starts_with('(') {
            assert!(line.ends_with(')'));
            continue;
        }
        if line == "%" {
            continue;
        }
        for word in line.split_whitespace().take_while(|w| !w.starts_with('(')) {
            assert!("OGMXYZIJSFTHRQAB".contains(&word[..1]), "{line}");
            assert!(word[1..].parse::<f32>().unwrap().is_finite(), "{line}");
        }
        if line.starts_with("G3 ") {
            assert!(line.contains(" I") && line.contains(" J") && line.contains(" F"));
        }
    }
    let peck = nc
        .split("Peck mounting holes)")
        .nth(1)
        .unwrap()
        .split("M09")
        .next()
        .unwrap();
    if p.post == Grbl {
        for unsupported in ["G83", "M06", "G43", "%", "O1001"] {
            assert!(!nc.contains(unsupported));
        }
        assert!(peck.matches("G1 Z").count() >= 4 * 4);
        assert!(peck.matches("G0 Z").count() >= 4 * 4);
        assert_eq!(peck.matches("G1 Z0.0000").count(), 4);
    } else {
        assert!(nc.starts_with("%\n") && nc.ends_with("M30\n%\n"));
        assert_eq!(nc.contains("O1001"), matches!(p.post, HaasNgc | Fanuc));
        assert_eq!(nc.contains("G91.1"), p.post == LinuxCnc);
        for t in 1..=5 {
            assert!(nc.contains(&format!("T{t} M06")) && nc.contains(&format!("G43 H{t} ")));
        }
        assert_eq!(peck.matches("G83 ").count(), 4);
        assert_eq!(peck.matches("\nG80\n").count(), 4);
        for line in peck.lines().filter(|l| l.starts_with("G83 ")) {
            for w in [" X", " Y", " Z0.0000", " R", " Q3.0000", " F"] {
                assert!(line.contains(w));
            }
        }
    }
}

#[test]
fn servo_bracket_all_posts() {
    let (doc, mesh) = bracket();
    let base = mesh.parts.iter().find(|p| p.name == "cnc_base").unwrap();
    for post in [Grbl, LinuxCnc, HaasNgc, Fanuc] {
        let p = plan_cnc_cam(
            &doc,
            &mesh,
            &CamOptions {
                post,
                ..Default::default()
            },
        );
        assert_eq!(p.stock_bounds_min, [-46., -32., 0.]);
        assert_eq!(p.stock_bounds_max, [46., 32., 24.]);
        assert_eq!(
            p.operations.iter().map(|o| o.kind).collect::<Vec<_>>(),
            [
                Facing,
                AdaptivePocket,
                ContourFinish,
                HelicalBore,
                PeckDrill,
                EdgeChamfer
            ]
        );
        assert_eq!(
            p.operations
                .iter()
                .map(|o| o.tool.number)
                .collect::<Vec<_>>(),
            [1, 2, 3, 3, 4, 5]
        );
        for (i, op) in p.operations.iter().enumerate() {
            assert_eq!(op.index, i);
            assert!(!op.moves.is_empty());
            assert!(
                op.moves
                    .iter()
                    .all(|m| m.op_index == i && m.rpm == op.rpm && m.feed_mm_min > 0.)
            );
            assert!(op.moves.windows(2).all(|s| s[0].to == s[1].from));
            assert!(op.est_time_sec > 0. && op.est_time_sec.is_finite());
            assert!((0.01..50.).contains(&op.mrr_cm3_min));
            assert!((0.0001..3.).contains(&op.spindle_power_kw));
            assert!((0.00001..120.).contains(&op.tool_deflection_um));
        }
        let rough = &p.operations[1];
        assert!(rough.moves.iter().any(|m| m.kind == CutArcCcw));
        assert!(
            rough.feed_mm_min
                > rough.rpm as f32 * rough.tool.chipload_mm * rough.tool.flutes as f32
        );
        let pitch = 64. / (64. / (rough.tool.diameter_mm * rough.tool.woc_ratio)).ceil();
        assert!(
            (rough.mrr_cm3_min - rough.tool.doc_mm * pitch * rough.feed_mm_min / 1000.).abs()
                < 0.001
        );
        let bore = &p.operations[3];
        assert!(bore.name.contains("H7 spring pass"));
        let ramp: Vec<_> = bore.moves.iter().filter(|m| m.kind == HelixCcw).collect();
        assert!(
            ramp.len() > 2
                && ramp
                    .iter()
                    .all(|m| m.from[2] > m.to[2] && m.arc_ij.is_some())
        );
        assert_eq!(ramp.last().unwrap().to[2], 0.);
        assert_eq!(ramp.last().unwrap().arc_ij, Some([-8.5, 0.]));
        for circle in bore.moves.iter().rev().skip(1).take(2) {
            assert_eq!(circle.kind, CutArcCcw);
            assert_eq!(circle.from, circle.to);
            assert_eq!(circle.to[2], 0.);
            assert_eq!(circle.arc_ij, Some([-8.5, 0.]));
        }
        assert!(
            p.verification.gouge_free && p.verification.clamp_clear,
            "{:?}",
            p.verification
        );
        assert_eq!(p.verification.clamp_collisions, 0);
        assert!(p.dexel.gouge_points.is_empty());
        assert!(p.verification.max_gouge_mm < 0.001);
        let expected = (92. * 64. * 24. - base.volume_mm3) / 1000.;
        assert!(
            (p.total_removed_cm3 - expected).abs() < expected * 0.015,
            "{} vs {expected}",
            p.total_removed_cm3
        );
        assert!(p.dexel.rest_material_volume_cm3() < 1.);
        assert!(p.setup_sheet_md.contains("6061-T6") && p.setup_sheet_md.contains("H7"));
        check_nc(&p);
        let half = simulate_dexel_stock(&p, 0.5);
        assert!(half.removed_volume_cm3() > 0. && half.removed_volume_cm3() < p.total_removed_cm3);
        assert!(half.rest_material_volume_cm3() > p.dexel.rest_material_volume_cm3());
        assert_eq!(simulate_dexel_stock(&p, 0.).removed_volume_cm3(), 0.);
        assert_eq!(simulate_dexel_stock(&p, 1.).stock_z, p.dexel.stock_z);
        if post == LinuxCnc {
            let (pos, colors, idx) = p.dexel.to_mesh_preview(0.5);
            assert_eq!(pos.len(), colors.len());
            assert!(!idx.is_empty() && idx.len() % 3 == 0);
            assert!(idx.iter().all(|&i| (i as usize) < pos.len()));
            assert_eq!(pos, half.to_mesh_preview(1.).0);
            assert_ne!(pos, p.dexel.to_mesh_preview(0.).0);
            let path = std::env::temp_dir().join(format!("parts-cam-{}.nc", std::process::id()));
            write_cnc_gcode(&path, &p).unwrap();
            assert_eq!(std::fs::read_to_string(&path).unwrap(), p.gcode);
            std::fs::remove_file(path).unwrap();
        }
    }
}

#[test]
fn injected_gouge_and_jaw_strike() {
    let (doc, mesh) = bracket();
    let p = plan_cnc_cam(&doc, &mesh, &CamOptions::default());
    let mut grid = simulate_dexel_stock(&p, 0.);
    let tool = &p.operations[2].tool;
    let mut m = CamMove {
        kind: CutLinear,
        from: [-8., 16., 10.],
        to: [8., 16., 10.],
        arc_ij: None,
        feed_mm_min: 500.,
        rpm: 12000,
        op_index: 2,
    };
    grid.apply_move(tool, &m);
    let v = grid.verify();
    assert!(!v.gouge_free && v.clamp_clear);
    assert!((v.max_gouge_mm - 4.).abs() < 0.001);
    assert!(v.diagnostics.iter().any(|s| s.starts_with("#GOUGE!")));
    assert!(!grid.gouge_points.is_empty());
    let volume = grid.removed_volume_cm3();
    m.kind = Rapid;
    m.from = [-50., 31., -1.];
    m.to = [50., 31., -1.];
    grid.apply_move(tool, &m);
    let v = grid.verify();
    assert!(!v.clamp_clear && v.clamp_collisions == 1);
    assert!(v.diagnostics.iter().any(|s| s.starts_with("#CLAMP!")));
    assert_eq!(grid.removed_volume_cm3(), volume);
}

#[test]
fn tall_part_preview_starts_at_first_midplane() {
    let (doc, mesh) = bracket();
    let opts = SliceOptions::for_doc(&doc);
    let (layer, _, _) = slice_layer_preview(&doc, &mesh, 0., &opts);
    assert_eq!(layer.layer_index, 0);
    assert_eq!(layer.z_mm, opts.layer_height_mm * 0.5);
    assert!(!layer.moves.is_empty());
}

#[test]
fn indexed_work_rotates_geometry_and_honors_switches() {
    let (doc, mesh) = bracket();
    let opts = CamOptions {
        setup_angles_deg: vec![[0., 0.], [90., 0.]],
        enable_spring_pass: false,
        enable_trochoidal: false,
        ..Default::default()
    };
    let p = plan_cnc_cam(&doc, &mesh, &opts);
    assert!(p.gcode.contains("G0 A90.000 B0.000"));
    assert!(!p.gcode.contains("spring pass"));
    assert!(
        p.operations
            .iter()
            .filter(|o| o.kind == AdaptivePocket)
            .flat_map(|o| &o.moves)
            .all(|m| m.arc_ij.is_none())
    );
    let last = simulate_dexel_stock(&p, 1.);
    assert_eq!(last.ny, 24);
    assert_ne!(last.target_z, p.dexel.target_z);
    assert!(
        p.total_removed_cm3 >= p.dexel.removed_volume_cm3() - 0.5
            && p.total_removed_cm3 < 92. * 64. * 24. / 1000.
    );
}

#[test]
fn blind_holes_keep_the_floor_and_use_matching_drills() {
    use parts_geom::{BRepAssembly, BoreSpec, Profile2D, add_bore, extrude};
    let (mut doc, _) = bracket();
    let plate = extrude(&Profile2D::rect(34., 16.), 9., "coupon").unwrap();
    let plate = add_bore(&plate, BoreSpec::blind("mount", [-10., 0.], 3., 5.)).unwrap();
    let plate = add_bore(&plate, BoreSpec::blind("dowel", [0., 0.], 5., 7.)).unwrap();
    let plate = add_bore(&plate, BoreSpec::through("mount2", [10., 0.], 4.5)).unwrap();
    let mesh = BRepAssembly::to_scene_mesh("coupon", &[plate], 0.04);
    doc.source = "machine coupon.dowel H6/g5".into();
    let p = plan_cnc_cam(
        &doc,
        &mesh,
        &CamOptions {
            dexel_resolution_mm: 0.5,
            ..Default::default()
        },
    );
    let drills: Vec<_> = p
        .operations
        .iter()
        .filter(|o| o.kind == PeckDrill)
        .collect();
    assert_eq!(drills.len(), 2);
    assert_ne!(drills[0].tool.number, drills[1].tool.number);
    for o in drills {
        let m = o.moves.iter().find(|m| m.kind == PeckCycle).unwrap();
        if o.tool.diameter_mm == 3. {
            assert_eq!(m.to, [-10., 0., 4.]);
        } else {
            assert_eq!(o.tool.diameter_mm, 4.5);
            assert_eq!(m.to, [10., 0., 0.]);
        }
    }
    let bore = p.operations.iter().find(|o| o.kind == HelicalBore).unwrap();
    assert!(bore.name.contains("H6 spring pass"));
    assert_eq!(
        bore.moves.iter().find(|m| m.kind == CutArcCcw).unwrap().to[2],
        2.
    );
    assert!(p.verification.gouge_free, "{:?}", p.verification);
}

#[test]
fn swept_ball_and_clockwise_arc_have_analytic_profiles() {
    let (doc, mesh) = bracket();
    let p = plan_cnc_cam(
        &doc,
        &mesh,
        &CamOptions {
            enable_trochoidal: false,
            ..Default::default()
        },
    );
    let mut grid = simulate_dexel_stock(&p, 0.);
    let mut tool = aluminum_6061_tools()[1].clone();
    tool.kind = ToolKind::BallEndmill;
    let mut m = CamMove {
        kind: CutLinear,
        from: [-10.5, 0.5, 20.],
        to: [10.5, 0.5, 20.],
        arc_ij: None,
        feed_mm_min: 500.,
        rpm: 12000,
        op_index: 1,
    };
    grid.apply_move(&tool, &m);
    let at = |g: &DexelGrid, x: usize, y: usize| g.stock_z[(32 + y) * g.nx + (46 + x)];
    assert_eq!(at(&grid, 0, 0), 20.);
    assert!((at(&grid, 0, 2) - (23. - 5f32.sqrt())).abs() < 0.0001);
    assert_eq!(at(&grid, 0, 4), 24.);
    tool.kind = ToolKind::FlatEndmill;
    m.kind = CutArcCw;
    m.from = [-10.5, 0.5, 17.];
    m.to = [11.5, 0.5, 17.];
    m.arc_ij = Some([11., 0.]);
    grid.apply_move(&tool, &m);
    assert_eq!(at(&grid, 0, 11), 17.);
    assert_eq!(at(&grid, 0, 0), 20.);
    assert_eq!(at(&grid, 0, 7), 24.);
    assert_eq!(grid.stock_z[21 * grid.nx + 46], 24.);
}

#[test]
fn rejects_empty_or_invalid_jobs_and_detects_raised_jaws() {
    let (doc, mesh) = bracket();
    for p in [
        plan_cnc_cam(&doc, &SceneMesh::default(), &CamOptions::default()),
        plan_cnc_cam(
            &doc,
            &mesh,
            &CamOptions {
                dexel_resolution_mm: 0.,
                ..Default::default()
            },
        ),
    ] {
        assert!(p.gcode.is_empty() && p.operations.is_empty());
        assert!(!p.verification.gouge_free && !p.verification.diagnostics.is_empty());
    }
    let p = plan_cnc_cam(
        &doc,
        &mesh,
        &CamOptions {
            stock: StockSpec {
                vise_jaw_height_mm: 3.,
                ..Default::default()
            },
            enable_helical_bores: false,
            enable_trochoidal: false,
            ..Default::default()
        },
    );
    assert!(!p.verification.clamp_clear);
    assert!(
        p.verification
            .diagnostics
            .iter()
            .any(|d| d.starts_with("#CLAMP!"))
    );
    assert!(!p.operations.iter().any(|o| o.kind == HelicalBore));
}

#[test]
fn partial_boundary_cells_preserve_billet_volume() {
    use parts_geom::{BRepAssembly, Profile2D, extrude};
    let (doc, _) = bracket();
    let solid = extrude(&Profile2D::rect(10.3, 12.7), 3., "blank").unwrap();
    let mesh = BRepAssembly::to_scene_mesh("blank", &[solid], 0.05);
    let p = plan_cnc_cam(
        &doc,
        &mesh,
        &CamOptions {
            dexel_resolution_mm: 1.3,
            enable_trochoidal: false,
            ..Default::default()
        },
    );
    let mut grid = simulate_dexel_stock(&p, 0.);
    let face = &p.operations[0];
    grid.apply_moves(&face.tool, &face.moves);
    assert!((grid.removed_volume_cm3() - 18.3 * 20.7 / 1000.).abs() < 1e-5);
    let (pos, _, _) = grid.to_mesh_preview(1.);
    assert!(pos.iter().all(|v| v[0] <= 9.151 && v[1] <= 10.351));
}
