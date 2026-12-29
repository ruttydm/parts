#![forbid(unsafe_code)]

use parts_geom::*;
use std::f32::consts::PI;

fn relative(actual: f32, want: f32) {
    let error = (actual / want - 1.).abs();
    assert!(
        error < 0.015,
        "got {actual}, expected {want}, relative error {error}"
    );
}
fn verify(report: &ExactBooleanReport, volume: f32) {
    let t = report.solid.validate_topology();
    assert!(
        report.watertight && t.valid && t.watertight,
        "{:?}",
        t.errors
    );
    assert_eq!((t.open_edges, t.non_manifold_edges), (0, 0));
    assert_eq!(report.analytic_face_count, t.face_count);
    relative(report.volume_mm3, volume);
    relative(t.volume_mm3, volume);
}
#[test]
fn circular_bore_and_hemispherical_boss() {
    let stock = box_solid(40., 32., 15., "stock").unwrap();
    let cutter = translate(&cylinder_solid(12., 20., "drill").unwrap(), 3., -4., -2.);
    let cut = exact_brep_boolean(&stock, &cutter, BooleanOp::Subtract, "cut").unwrap();
    verify(&cut, 15. * (40. * 32. - PI * 36.));
    assert!(cut.solid.faces.iter().any(|f| f.path == "b.bore_wall"
        && matches!(f.surface, AnalyticSurface::Cylinder { inward: true, .. })));
    let top = cut
        .solid
        .face_by_id(cut.solid.resolve_face("a.top").unwrap())
        .unwrap();
    assert_eq!(top.loops.len(), 2);
    assert!(top.lineage.history.contains(&"stock.top".to_owned()));
    let ball = translate(&sphere_solid(20., "ball").unwrap(), 2., 1., 15.);
    let boss = exact_brep_boolean(&ball, &stock, BooleanOp::Union, "boss").unwrap();
    verify(&boss, 40. * 32. * 15. + 2. * PI * 1000. / 3.);
    assert!(
        boss.solid
            .faces
            .iter()
            .any(|f| matches!(f.surface, AnalyticSurface::Sphere { .. }))
    );
}

#[test]
fn steinmetz_and_skew_cylinder_intersections() {
    let a = translate(&cylinder_solid(20., 80., "rod").unwrap(), 0., 0., -40.);
    for angle in [90f32, 65.] {
        let b = rotate_xyz(&a, 0., angle, 0.);
        let report = exact_brep_boolean(&a, &b, ExactBooleanOp::Intersect, "cross").unwrap();
        verify(&report, 16. * 1000. / (3. * angle.to_radians().sin()));
        assert!(
            report
                .solid
                .faces
                .iter()
                .all(|f| matches!(f.surface, AnalyticSurface::Cylinder { .. }))
        );
        assert!(!report.extended_trims.is_empty());
        for (&id, trim) in &report.extended_trims {
            let edge = &report.solid.edges[id as usize];
            assert!(
                trim.eval(0.)
                    .dist(report.solid.vertices[edge.start as usize].pos.into())
                    < 1e-5
            );
            for t in [0., 0.17, 0.61, 1.] {
                let p = trim.eval(t);
                for cyl in [&a, &b] {
                    let AnalyticSurface::Cylinder {
                        origin,
                        axis,
                        radius,
                        ..
                    } = cyl.faces[0].surface
                    else {
                        panic!()
                    };
                    let d = p
                        .sub(origin.into())
                        .cross(Vec3d::from(axis).normalize())
                        .len();
                    assert!((d - radius as f64).abs() < 1e-6);
                }
            }
        }
    }
}

#[test]
fn open_shells_have_constant_wall_and_floor() {
    let box1 = box_solid(30., 25., 20., "case").unwrap();
    let cyl = cylinder_solid(20., 20., "cup").unwrap();
    let spec = ShellSpec {
        thickness_mm: 2.,
        open_faces: vec!["top".into()],
        outward: false,
    };
    for s in [&box1, &cyl] {
        let shell = exact_shell_solid(s, &spec, "shell").unwrap();
        assert!(shell.mesh.watertight && shell.solid.validate_topology().valid);
        assert_eq!(shell.rim_paths.len(), 1);
        for f in shell
            .solid
            .faces
            .iter()
            .filter(|f| f.path.ends_with(".outer"))
        {
            let inner = shell
                .solid
                .faces
                .iter()
                .find(|g| g.path == format!("{}.inner", f.path.strip_suffix(".outer").unwrap()))
                .unwrap();
            let gap = match (&f.surface, &inner.surface) {
                (
                    AnalyticSurface::Plane {
                        origin: a, normal, ..
                    },
                    AnalyticSurface::Plane { origin: b, .. },
                ) => a.sub(*b).dot(*normal),
                (
                    AnalyticSurface::Cylinder { radius: a, .. },
                    AnalyticSurface::Cylinder { radius: b, .. },
                ) => a - b,
                _ => panic!(),
            };
            assert!((gap - spec.thickness_mm).abs() < 0.02);
        }
    }
    let cup = exact_shell_solid(&cyl, &spec, "cup").unwrap();
    relative(cup.mesh.parts[0].volume_mm3, PI * (100. * 20. - 64. * 18.));
    assert!(
        exact_shell_solid(
            &cyl,
            &ShellSpec {
                thickness_mm: 10.,
                ..spec
            },
            "collapsed"
        )
        .unwrap_err()
        .contains("#WALL!")
    );
}

#[test]
fn variable_three_edge_corner_is_tangent_and_closed() {
    let s = box_solid(32., 28., 26., "body").unwrap();
    let specs = s
        .edges
        .iter()
        .filter(|e| e.start == 0 || e.end == 0)
        .map(|e| EdgeFilletSpec {
            edge_id: e.id,
            radius: RadiusLaw::CubicHermite(1.5, 4.),
        })
        .collect::<Vec<_>>();
    assert_eq!(specs.len(), 3);
    let r = exact_multi_edge_fillet(&s, &specs, "round").unwrap();
    assert!(r.mesh.watertight && r.watertight);
    assert_eq!((r.corners.len(), r.patches.len()), (1, 3));
    assert!(r.max_tangency_err_deg < 0.01);
    let corner = &r.corners[0];
    assert!((corner.radius_mm - 1.5).abs() < 1e-6);
    for (spec, p) in specs.iter().zip(&r.patches) {
        assert!(p.surface.is_rational());
        let start = if s.edges[spec.edge_id as usize].start == 0 {
            0.
        } else {
            1.
        };
        for i in 0..=20 {
            let t = i as f64 / 20.;
            let surface = &p.surface;
            let xyz = Vec3d::from(surface.eval(start, t));
            let n = Vec3d::from(surface.normal(start, t));
            let radial = xyz.sub(corner.center);
            assert!((radial.len() - 1.5).abs() < 1e-6);
            assert!(n.cross(radial.normalize()).len() < 1e-5);
            let u = start + (1. - 2. * start) * t;
            let chord = Vec3d::from(surface.eval(u, 0.)).dist(surface.eval(u, 1.).into());
            assert!((chord / 2f64.sqrt() - spec.radius.eval(t)).abs() < 1e-6);
        }
    }
    assert!(r.mesh.parts[0].volume_mm3 < 32. * 28. * 26.);
}

#[test]
fn signed_draft_and_neutral_plane() {
    let s = box_solid(40., 30., 18., "stock").unwrap();
    let audit = |s: &BRepSolid| audit_draft_angles(&s.tessellate(0.01), Vec3::Z, 2.);
    let before = audit(&s);
    assert_eq!(before.violations.len(), 4);
    assert!(
        before
            .violations
            .iter()
            .all(|v| v.code == "#DRAFT!" && !v.undercut)
    );
    assert!((before.insufficient_area_mm2 - 140. * 18.).abs() < 0.01);
    let spec = DraftSpec {
        pull_dir: Vec3::Z,
        z_neutral: 0.,
        deg: 2.5,
    };
    let out = apply_draft_angles(&s, &spec, "draft").unwrap();
    assert!(out.validate_topology().valid);
    assert!(audit(&out).passes());
    for v in &out.vertices {
        let taper = 20. - v.pos.x.abs();
        assert!((taper - v.pos.z * spec.deg.to_radians().tan()).abs() < 1e-4);
    }
    let negative = apply_draft_angles(&s, &DraftSpec { deg: -2.5, ..spec }, "undercut").unwrap();
    assert!(audit(&negative).violations.iter().all(|v| v.undercut));
    assert!(audit(&negative).undercut_area_mm2 > 0.);
}

#[test]
fn clipping_convex_cells_and_blind_bores() {
    let a = box_solid(20., 20., 20., "stock").unwrap();
    let b = translate(&a, 7., 9., 8.);
    let overlap = 13. * 11. * 12.;
    for (op, want) in [
        (BooleanOp::Union, 16000. - overlap),
        (BooleanOp::Subtract, 8000. - overlap),
        (BooleanOp::Intersect, overlap),
    ] {
        let r = exact_brep_boolean(&a, &b, op, "cells").unwrap();
        verify(&r, want);
    }
    let drill = translate(&cylinder_solid(8., 20., "drill").unwrap(), 0., 0., 12.);
    let cut = exact_brep_boolean(&a, &drill, BooleanOp::Subtract, "blind").unwrap();
    verify(&cut, 8000. - 8. * PI * 16.);
    let boss = exact_brep_boolean(&a, &drill, BooleanOp::Union, "boss").unwrap();
    verify(&boss, 8000. + 12. * PI * 16.);
}
#[test]
fn offset_round_solids_and_cone_and_adjacent_rims() {
    let closed = ShellSpec {
        thickness_mm: 1.,
        open_faces: vec![],
        outward: false,
    };
    let ball = sphere_solid(20., "ball").unwrap();
    let s = exact_shell_solid(&ball, &closed, "shell").unwrap();
    relative(s.mesh.parts[0].volume_mm3, 4. * PI * (1000. - 729.) / 3.);
    let torus = torus_solid(40., 12., "torus").unwrap();
    let s = exact_shell_solid(&torus, &closed, "hollow").unwrap();
    relative(s.mesh.parts[0].volume_mm3, 2. * PI * PI * 20. * (36. - 25.));
    let cone = cone_solid(20., 30., 20., "cone").unwrap();
    let s = exact_shell_solid(
        &cone,
        &ShellSpec {
            open_faces: vec!["top".into()],
            ..closed.clone()
        },
        "cup",
    )
    .unwrap();
    let inner = s
        .solid
        .faces
        .iter()
        .find(|f| matches!(f.surface, AnalyticSurface::Cone { inward: true, .. }))
        .unwrap();
    let AnalyticSurface::Cone { r_top, .. } = inner.surface else {
        panic!()
    };
    assert!(((15. - r_top) / 1f32.hypot(0.25) - 1.).abs() < 1e-4);
    let s = box_solid(18., 20., 22., "box").unwrap();
    let case = exact_shell_solid(
        &s,
        &ShellSpec {
            open_faces: vec!["front".into(), "top".into()],
            outward: true,
            ..closed
        },
        "case",
    )
    .unwrap();
    assert!(case.mesh.watertight);
}
#[test]
fn nurbs_normal_offset_and_trimmed_marching() {
    let face = |surface| TrimmedNurbsFace {
        surface,
        face_path: "sheet".into(),
        outer_loop: TrimLoop2D::rect(0., 1., 0., 1., true),
        inner_loops: vec![],
        color_rgb: [0.5; 3],
        is_inward: false,
    };
    let a = face(NurbsSurface::plane(
        [0.; 3],
        [1., 0., 0.],
        [0., 1., 0.],
        20.,
        18.,
    ));
    let b = face(NurbsSurface::plane(
        [12., -1., -10.],
        [0., 1., 0.],
        [0., 0., 1.],
        20.,
        20.,
    ));
    let traces = trimmed_nurbs_intersections(&a, &b, 1e-6);
    assert!(!traces.is_empty());
    assert!(
        traces
            .iter()
            .flat_map(|c| &c.points_3d)
            .all(|p| (p[0] - 12.).abs() < 1e-5 && p[2].abs() < 1e-5)
    );
    let offset = NurbsOffset {
        source: a,
        distance_mm: -1.25,
    };
    assert_eq!(offset.eval(0.5, 0.5).unwrap(), [10., 9., -1.25]);
    relative(
        offset.shell_mesh(0.02).unwrap().parts[0].volume_mm3,
        20. * 18. * 1.25,
    );
}
#[test]
fn individual_linear_fillet_and_cylindrical_draft() {
    let s = box_solid(20., 20., 20., "stock").unwrap();
    let fillet = exact_multi_edge_fillet(
        &s,
        &[EdgeFilletSpec {
            edge_id: 0,
            radius: RadiusLaw::Linear {
                start_r: 1.,
                end_r: 3.,
            },
        }],
        "blend",
    )
    .unwrap();
    assert!(fillet.watertight && fillet.corners.is_empty());
    let cylinder = cylinder_solid(20., 20., "pin").unwrap();
    let spec = DraftSpec {
        pull_dir: Vec3::Z,
        z_neutral: 10.,
        deg: 3.,
    };
    let out = apply_draft_angles(&cylinder, &spec, "tapered").unwrap();
    assert!(audit_draft_angles(&out.tessellate(0.01), Vec3::Z, 2.).passes());
}
#[test]
fn two_adjacent_edges_have_a_local_tangent_runout() {
    let s = box_solid(25., 25., 25., "box").unwrap();
    let specs = s
        .edges
        .iter()
        .filter(|e| e.start == 0 || e.end == 0)
        .take(2)
        .map(|e| EdgeFilletSpec {
            edge_id: e.id,
            radius: RadiusLaw::Constant(2.),
        })
        .collect::<Vec<_>>();
    let f = exact_multi_edge_fillet(&s, &specs, "joined").unwrap();
    assert_eq!(f.runout_edges.len(), 1);
    assert!(f.watertight && f.max_tangency_err_deg < 0.01);
}
#[test]
fn off_center_spherical_cap_and_torus_equator() {
    let s = box_solid(60., 60., 20., "stock").unwrap();
    let ball = translate(&sphere_solid(24., "ball").unwrap(), 0., 0., 24.);
    let r = exact_brep_boolean(&s, &ball, BooleanOp::Intersect, "cap").unwrap();
    relative(r.volume_mm3, PI * 8. * 8. * (12. - 8. / 3.));
    let ring = translate(&torus_solid(30., 10., "ring").unwrap(), 0., 0., 20.);
    let r = exact_brep_boolean(&s, &ring, BooleanOp::Union, "boss").unwrap();
    verify(&r, 60. * 60. * 20. + PI * PI * 15. * 25.);
}
#[test]
fn skew_axes_with_nonzero_separation_and_oblique_plane() {
    let a = translate(&cylinder_solid(20., 80., "rod").unwrap(), 0., 0., -40.);
    let b = translate(&rotate_xyz(&a, 0., 70., 0.), 0., 3., 0.);
    let cuts = exact_surface_intersections(&a.faces[0].surface, &b.faces[0].surface).unwrap();
    assert_eq!(cuts.len(), 4);
    for c in cuts {
        let SurfaceIntersection::CylinderBranch(c) = c else {
            panic!()
        };
        for i in 0..=32 {
            let p = c.eval(i as f64 / 32.);
            for s in [&a, &b] {
                let AnalyticSurface::Cylinder {
                    origin,
                    axis,
                    radius,
                    ..
                } = s.faces[0].surface
                else {
                    panic!()
                };
                let r = p
                    .sub(origin.into())
                    .cross(Vec3d::from(axis).normalize())
                    .len();
                assert!((r - radius as f64).abs() < 1e-6);
            }
        }
    }
    let n = Vec3::new(0.5, 0., 1.).normalize();
    let plane = AnalyticSurface::Plane {
        origin: Vec3::ZERO,
        normal: n,
        u_axis: Vec3::Y,
    };
    let ellipse = exact_surface_intersections(&plane, &a.faces[0].surface).unwrap();
    let SurfaceIntersection::Ellipse { center, u, v } = ellipse[0] else {
        panic!()
    };
    for i in 0..32 {
        let t = i as f32 * PI / 16.;
        let p = center.add(u.scale(t.cos())).add(v.scale(t.sin()));
        assert!(n.dot(p).abs() < 1e-5);
        assert!((p.x.hypot(p.y) - 10.).abs() < 1e-5);
    }
    let skew = exact_brep_boolean(&a, &b, BooleanOp::Intersect, "skew").unwrap();
    assert!(skew.mesh.watertight && skew.solid.validate_topology().valid);
}

#[test]
fn parallel_generators_and_revolved_sections() {
    let a = cylinder_solid(10., 20., "a").unwrap();
    let b = translate(&a, 6., 0., 0.);
    let hits = exact_surface_intersections(&a.faces[0].surface, &b.faces[0].surface).unwrap();
    assert_eq!(hits.len(), 2);
    for hit in hits {
        let SurfaceIntersection::Line { origin, direction } = hit else {
            panic!()
        };
        assert_eq!(direction, Vec3::Z);
        assert!((origin.x - 3.).abs() < 1e-5 && (origin.y.abs() - 4.).abs() < 1e-5);
    }
    let plane = AnalyticSurface::Plane {
        origin: Vec3::new(0., 0., 3.),
        normal: Vec3::Z,
        u_axis: Vec3::X,
    };
    let section_radii = |s: &AnalyticSurface| {
        exact_surface_intersections(s, &plane)
            .unwrap()
            .into_iter()
            .map(|curve| {
                let SurfaceIntersection::Ellipse { center, u, v } = curve else {
                    panic!()
                };
                assert_eq!(center.z, 3.);
                assert_eq!(u.len(), v.len());
                u.len()
            })
            .collect::<Vec<_>>()
    };
    let torus = torus_solid(30., 10., "ring").unwrap();
    assert_eq!(section_radii(&torus.faces[0].surface), [11., 19.]);
    let cone = cone_solid(10., 30., 10., "taper").unwrap();
    let wall = cone
        .faces
        .iter()
        .find(|f| matches!(f.surface, AnalyticSurface::Cone { .. }))
        .unwrap();
    assert_eq!(section_radii(&wall.surface), [8.]);
}
