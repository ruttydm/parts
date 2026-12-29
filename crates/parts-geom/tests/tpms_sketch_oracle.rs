use parts_geom::bvh::MeshBvh;
use parts_geom::sketch2d::{Sketch2D, SketchConstraint, SketchStatus, sketch_to_profile2d};
use parts_geom::tpms::{
    StressFieldSample, TpmsKind, TpmsSpec, eval_local_density, generate_tpms_lattice_mesh,
};
use parts_geom::{Aabb, SurfaceKind, Vec3, ops};

#[test]
fn tpms_stress_graded_gyroid_schwarzp_diamond_watertight_and_mass_saving() {
    // 24 × 16 × 16 mm design box: left side (-X) carries high FEA stress, right side (+X) low stress
    let bounds = Aabb {
        min: Vec3::new(-12.0, -8.0, 0.0),
        max: Vec3::new(12.0, 8.0, 16.0),
    };
    let stress_samples = vec![
        StressFieldSample {
            pos: Vec3::new(-9.0, 0.0, 8.0),
            normalized_stress: 1.0,
        },
        StressFieldSample {
            pos: Vec3::new(-9.0, -5.0, 4.0),
            normalized_stress: 0.95,
        },
        StressFieldSample {
            pos: Vec3::new(9.0, 0.0, 8.0),
            normalized_stress: 0.0,
        },
        StressFieldSample {
            pos: Vec3::new(9.0, 5.0, 12.0),
            normalized_stress: 0.05,
        },
    ];

    for kind in [TpmsKind::Gyroid, TpmsKind::SchwarzP, TpmsKind::Diamond] {
        let spec = TpmsSpec {
            kind,
            cell_size_mm: 8.0,
            min_density: 0.18,
            max_density: 0.62,
            skin_thickness_mm: 0.0,
            resolution_mm: 0.9,
        };

        // Field density grading check
        let rho_hi = eval_local_density(Vec3::new(-9.0, 0.0, 8.0), &spec, &stress_samples);
        let rho_lo = eval_local_density(Vec3::new(9.0, 0.0, 8.0), &spec, &stress_samples);
        assert!(
            rho_hi > rho_lo + 0.25,
            "{kind:?}: high-stress density ({rho_hi}) must exceed low-stress density ({rho_lo})"
        );

        let (mesh, report) =
            generate_tpms_lattice_mesh(bounds, &spec, &stress_samples, None, "lattice");

        assert_eq!(report.kind, kind);
        assert!(
            report.triangle_count > 500,
            "{kind:?}: expected dense TPMS mesh, got {} tris",
            report.triangle_count
        );
        assert_eq!(
            report.watertight_boundary_edges, 0,
            "{kind:?}: Marching Tetrahedra mesh must have 0 open boundary edges"
        );
        assert!(report.is_manifold, "{kind:?}: TPMS mesh must be manifold");
        assert!(
            mesh.watertight,
            "{kind:?}: SceneMesh must report watertight"
        );
        assert!(
            report.mass_saving_pct >= 35.0 && report.mass_saving_pct <= 85.0,
            "{kind:?}: expected mass saving in 35%..85%, got {:.1}% (solid_frac={:.3})",
            report.mass_saving_pct,
            report.solid_fraction
        );
        assert!(report.min_strut_mm > 0.2);

        // Verify indexed mesh uses shared vertices and Freeform surface classification
        assert!(mesh.vertices.len() < mesh.indices.len());
        assert_eq!(mesh.faces[0].kind, SurfaceKind::Freeform);
        for v in &mesh.vertices {
            let n = Vec3::from_array(v.normal);
            assert!(n.len().is_finite() && (n.len() - 1.0).abs() < 1e-2);
        }

        // Verify actual 3D solid mesh concentrates strictly MORE material in high-stress half (-X)
        // than in low-stress half (+X) via BVH point-in-solid sampling
        let bvh = MeshBvh::from_scene(&mesh);
        let mut hi_hits = 0usize;
        let mut lo_hits = 0usize;
        for ix in 0..8 {
            let x_hi = -11.0 + ix as f32 * 1.25;
            let x_lo = 1.5 + ix as f32 * 1.25;
            for iy in 0..6 {
                let y = -6.5 + iy as f32 * 2.6;
                for iz in 0..6 {
                    let z = 1.5 + iz as f32 * 2.6;
                    if bvh.point_inside(Vec3::new(x_hi, y, z)) {
                        hi_hits += 1;
                    }
                    if bvh.point_inside(Vec3::new(x_lo, y, z)) {
                        lo_hits += 1;
                    }
                }
            }
        }
        assert!(
            hi_hits > lo_hits + 15,
            "{kind:?}: high-stress zone must have strictly higher solid fill (hi={hi_hits}, lo={lo_hits})"
        );
    }
}

#[test]
fn tpms_with_conformal_skin_and_enclosing_solid_bvh_is_watertight() {
    let cyl = ops::cylinder_solid(20.0, 16.0, "core_cyl").expect("cylinder solid");
    let cyl_mesh = cyl.tessellate(0.15);
    let cyl_bvh = MeshBvh::from_scene(&cyl_mesh);

    let spec = TpmsSpec {
        kind: TpmsKind::Gyroid,
        cell_size_mm: 8.0,
        min_density: 0.22,
        max_density: 0.35,
        skin_thickness_mm: 1.0,
        resolution_mm: 1.0,
    };

    let (mesh, report) =
        generate_tpms_lattice_mesh(cyl_mesh.bounds, &spec, &[], Some(&cyl_bvh), "skinned_core");
    assert_eq!(report.watertight_boundary_edges, 0);
    assert!(report.is_manifold);
    assert!(mesh.watertight);
    assert!(report.triangle_count > 400);
    assert!(report.mass_saving_pct > 25.0);
}

#[test]
fn sketch2d_bracket_cam_fully_constrained_under_over_and_extrude_to_brep() {
    // Build a precision 60 × 40 mm bracket/cam plate with an internal Ø16 mm concentric bore
    // located via a R15 construction pitch circle tangent to both datum edges L0 and L1.
    // Deliberately initialize vertices with noisy guesses to verify nonlinear LM convergence!
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(2.5, -3.0);
    let p1 = sk.add_point(55.0, 4.0);
    let p2 = sk.add_point(64.0, 45.0);
    let p3 = sk.add_point(-3.0, 36.0);
    let p4 = sk.add_construction_point(18.0, 19.0);
    let p5 = sk.add_construction_point(22.0, 12.0);

    let l0 = sk.add_line(p0, p1);
    let l1 = sk.add_line(p0, p3);
    let l2 = sk.add_line(p1, p2);
    let _l3 = sk.add_line(p3, p2);

    let c_pitch = sk.add_construction_circle(p4, 12.0);
    let c_bore = sk.add_circle(p5, 6.0);

    // 14 variables (6 pts × 2 + 2 radii) constrained by 14 independent equations
    sk.add_constraint(SketchConstraint::FixedPoint {
        point: p0,
        x: 0.0,
        y: 0.0,
    });
    sk.add_constraint(SketchConstraint::Horizontal { p1: p0, p2: p1 });
    sk.add_constraint(SketchConstraint::Distance {
        p1: p0,
        p2: p1,
        dist: 60.0,
    });
    sk.add_constraint(SketchConstraint::Vertical { p1: p0, p2: p3 });
    sk.add_constraint(SketchConstraint::Distance {
        p1: p0,
        p2: p3,
        dist: 40.0,
    });
    sk.add_constraint(SketchConstraint::Perpendicular {
        line1: l0,
        line2: l2,
    });
    sk.add_constraint(SketchConstraint::EqualLength {
        line1: l1,
        line2: l2,
    });
    sk.add_constraint(SketchConstraint::Radius {
        circle: c_pitch,
        radius: 15.0,
    });
    sk.add_constraint(SketchConstraint::TangentLineCircle {
        line: l0,
        circle: c_pitch,
    });
    sk.add_constraint(SketchConstraint::TangentLineCircle {
        line: l1,
        circle: c_pitch,
    });
    sk.add_constraint(SketchConstraint::Concentric {
        circle1: c_pitch,
        circle2: c_bore,
    });
    sk.add_constraint(SketchConstraint::Radius {
        circle: c_bore,
        radius: 8.0,
    });

    // 1. FullyConstrained solve & residual < 1e-6
    let mut solved = sk.clone();
    let report = solved.solve();
    assert_eq!(
        report.status,
        SketchStatus::FullyConstrained,
        "expected FullyConstrained, got {:?} (diag={:?}, rank={}/{})",
        report.status,
        report.diagnostic,
        report.jacobian_rank,
        report.variables
    );
    assert!(
        report.max_residual < 1e-6,
        "max_residual={} >= 1e-6",
        report.max_residual
    );
    assert!(report.rms_residual < 1e-6);
    assert!(report.diagnostic.is_none());

    // Verify exact solved coordinates
    let q0 = solved.point(p0).unwrap();
    let q1 = solved.point(p1).unwrap();
    let q2 = solved.point(p2).unwrap();
    let q3 = solved.point(p3).unwrap();
    let qb = solved.point(p5).unwrap();
    let rb = solved.circle(c_bore).unwrap().radius;
    assert!((q0.x - 0.0).abs() < 1e-6 && (q0.y - 0.0).abs() < 1e-6);
    assert!((q1.x - 60.0).abs() < 1e-6 && (q1.y - 0.0).abs() < 1e-6);
    assert!((q2.x - 60.0).abs() < 1e-6 && (q2.y - 40.0).abs() < 1e-6);
    assert!((q3.x - 0.0).abs() < 1e-6 && (q3.y - 40.0).abs() < 1e-6);
    assert!((qb.x - 15.0).abs() < 1e-6 && (qb.y - 15.0).abs() < 1e-6);
    assert!((rb - 8.0).abs() < 1e-6);

    // 2. Convert solved sketch directly to Profile2D and extrude into a valid watertight BRepSolid!
    let profile = sketch_to_profile2d(&solved, 24).expect("sketch_to_profile2d must succeed");
    assert_eq!(profile.holes.len(), 1, "expected 1 bore hole in profile");
    let solid = ops::extrude(&profile, 8.0, "cam_bracket").expect("extrude must succeed");
    let topo = solid.validate_topology();
    assert!(
        topo.valid && topo.watertight,
        "extruded sketch solid must be valid & watertight: {:?}",
        topo.errors
    );
    let expected_vol = (60.0 * 40.0 - std::f32::consts::PI * 8.0 * 8.0) * 8.0;
    assert!(
        (topo.volume_mm3 - expected_vol).abs() < 25.0,
        "volume={} vs expected={}",
        topo.volume_mm3,
        expected_vol
    );

    // 3. Negative test: drop one Distance constraint -> MUST report `#UNDERCONSTRAINED` (free_dof = 1)
    let mut under = sk.clone();
    under.constraints.remove(2); // remove width=60 constraint
    let under_rep = under.solve();
    assert_eq!(
        under_rep.status,
        SketchStatus::UnderConstrained { free_dof: 1 },
        "expected UnderConstrained(1), got {:?}",
        under_rep.status
    );
    assert!(
        under_rep
            .diagnostic
            .as_deref()
            .is_some_and(|d| d.contains("#UNDERCONSTRAINED")),
        "expected #UNDERCONSTRAINED diagnostic, got {:?}",
        under_rep.diagnostic
    );

    // 4. Negative test: add conflicting Distance(p3, p2, 75.0) -> MUST report `#OVERCONSTRAINED`
    let mut over = sk.clone();
    over.add_named_constraint(
        "ConflictingTopWidth",
        SketchConstraint::Distance {
            p1: p3,
            p2,
            dist: 75.0,
        },
    );
    let over_rep = over.solve();
    match &over_rep.status {
        SketchStatus::OverConstrained { conflicting } => {
            assert!(
                !conflicting.is_empty(),
                "OverConstrained must report conflicting constraint labels"
            );
        }
        other => panic!("expected OverConstrained, got {other:?}"),
    }
    assert!(
        over_rep
            .diagnostic
            .as_deref()
            .is_some_and(|d| d.contains("#OVERCONSTRAINED")),
        "expected #OVERCONSTRAINED diagnostic, got {:?}",
        over_rep.diagnostic
    );
}

#[test]
fn sketch2d_additional_constraints_symmetric_angle_parallel_point_on_line_and_arc() {
    // Symmetric rounded lug exercising Arc2D, AngleDeg, Parallel, EqualLength,
    // PointOnLine, Coincident, SymmetricX, and SymmetricY (17 vars, 17 independent eqs)
    let mut sk = Sketch2D::new();
    let p_bl = sk.add_point(-18.0, -2.0);
    let p_br = sk.add_point(21.0, 3.0);
    let p_tr = sk.add_point(16.0, 22.0);
    let p_tl = sk.add_point(-14.0, 18.0);
    let p_arc_c = sk.add_construction_point(1.0, 22.0);
    let p_mid = sk.add_construction_point(0.5, 1.0);
    let p_on = sk.add_construction_point(2.0, 1.5);
    let p_coinc = sk.add_construction_point(-1.0, -1.5);

    let l_bot = sk.add_line(p_bl, p_br);
    let l_right = sk.add_line(p_br, p_tr);
    let _arc_top = sk.add_arc(p_arc_c, p_tr, p_tl, 12.0, true);
    let l_left = sk.add_line(p_tl, p_bl);

    sk.add_constraint(SketchConstraint::FixedPoint {
        point: p_bl,
        x: -15.0,
        y: 0.0,
    });
    sk.add_constraint(SketchConstraint::SymmetricX {
        p1: p_bl,
        p2: p_br,
        axis_x: 0.0,
    });
    sk.add_constraint(SketchConstraint::AngleDeg {
        line1: l_bot,
        line2: l_right,
        angle_deg: 90.0,
    });
    sk.add_constraint(SketchConstraint::Distance {
        p1: p_br,
        p2: p_tr,
        dist: 20.0,
    });
    sk.add_constraint(SketchConstraint::Parallel {
        line1: l_left,
        line2: l_right,
    });
    sk.add_constraint(SketchConstraint::EqualLength {
        line1: l_left,
        line2: l_right,
    });
    sk.add_constraint(SketchConstraint::Horizontal {
        p1: p_tl,
        p2: p_arc_c,
    });
    sk.add_constraint(SketchConstraint::SymmetricY {
        p1: p_arc_c,
        p2: p_mid,
        axis_y: 10.0,
    });
    sk.add_constraint(SketchConstraint::PointOnLine {
        point: p_on,
        line: l_bot,
    });
    sk.add_constraint(SketchConstraint::Vertical {
        p1: p_arc_c,
        p2: p_on,
    });
    sk.add_constraint(SketchConstraint::Coincident {
        p1: p_on,
        p2: p_coinc,
    });

    let rep = sk.solve();
    assert_eq!(
        rep.status,
        SketchStatus::FullyConstrained,
        "status={:?}, diag={:?}",
        rep.status,
        rep.diagnostic
    );
    assert!(rep.max_residual < 1e-6);

    let prof = sk.to_profile2d(16).expect("arc profile must convert");
    let solid = ops::extrude(&prof, 5.0, "arc_lug").expect("extrude arc lug");
    let topo = solid.validate_topology();
    assert!(topo.valid && topo.watertight, "errors={:?}", topo.errors);
}
