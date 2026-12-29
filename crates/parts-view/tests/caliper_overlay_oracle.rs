#![forbid(unsafe_code)]

use std::collections::{BTreeMap, HashSet};
use std::sync::{Arc, Mutex};

use parts_geom::{
    Aabb, BoreSpec, DiffTag, EdgeSegment, PartInstance, PartKind, SceneMesh, Vec3, Vertex,
    add_bore, box_solid, build_bearing_block,
};
use parts_view::{
    CadCompositor, CaliperKind, HeadlessRenderOpts, OrbitCamera, RenderMode, VIEWPORT_SLOT,
    ViewPreset, ViewportState, measure_face_paths, measure_faces, render_mesh_png,
    render_mesh_rgba,
};
use rune::compose::Compositor;

fn distinct_luma_count(rgba: &[u8]) -> usize {
    let mut lumas = HashSet::new();
    for px in rgba.as_chunks::<4>().0 {
        let y = ((px[0] as u32 * 54 + px[1] as u32 * 183 + px[2] as u32 * 19) >> 8) as u8;
        lumas.insert(y);
    }
    lumas.len()
}

fn mean_abs_rgb_diff(a: &[u8], b: &[u8]) -> f32 {
    assert_eq!(a.len(), b.len());
    let mut sum = 0u64;
    let mut n = 0u64;
    for (pa, pb) in a.as_chunks::<4>().0.iter().zip(b.as_chunks::<4>().0) {
        sum += (pa[0] as i32 - pb[0] as i32).unsigned_abs() as u64;
        sum += (pa[1] as i32 - pb[1] as i32).unsigned_abs() as u64;
        sum += (pa[2] as i32 - pb[2] as i32).unsigned_abs() as u64;
        n += 3;
    }
    sum as f32 / n.max(1) as f32
}

fn point_to_segment_dist_2d(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let len_sq = abx * abx + aby * aby;
    let t = if len_sq > 1e-6 {
        (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let cx = a[0] + abx * t;
    let cy = a[1] + aby * t;
    ((p[0] - cx).powi(2) + (p[1] - cy).powi(2)).sqrt()
}

fn is_caliper_amber(px: [u8; 4]) -> bool {
    let (r, g, b) = (px[0], px[1], px[2]);
    r >= 195 && g >= 115 && b <= 145 && r > g.saturating_add(25) && g > b.saturating_add(45)
}

#[test]
fn oracle_bearing_block_plane_plane_and_cylinder_cylinder_caliper() {
    // 1. Real bearing-block (default params: flange_h=8 mm, depth=18 mm, pitch=54 mm, bore_d=22.2 mm)
    let nominal = build_bearing_block(&BTreeMap::new(), None);

    // Plane-Plane: bottom <-> top (clean suffix resolution -> housing.base_bottom <-> housing.base_top)
    let pp = measure_face_paths(&nominal, "bottom", "top").expect("plane-plane bottom..top");
    assert_eq!(pp.kind, CaliperKind::PlaneToPlane);
    assert_eq!(pp.face_a, "housing.base_bottom");
    assert_eq!(pp.face_b, "housing.base_top");
    assert!(
        (pp.primary_mm - 8.0).abs() < 0.02,
        "expected 8.000 mm flange height, got {:.4} mm",
        pp.primary_mm
    );
    let ang = pp.angle_deg.expect("plane-plane angle");
    assert!(
        (ang - 180.0).abs() < 0.1 || ang.abs() < 0.1,
        "expected parallel planes (0° or 180°), got {ang:.2}°"
    );
    assert!(
        (pp.min_surface_gap_mm - 8.0).abs() < 0.02,
        "expected 8.000 mm min surface gap, got {:.4} mm",
        pp.min_surface_gap_mm
    );
    assert!(
        (pp.delta_xyz_mm[2] - 8.0).abs() < 0.02,
        "expected dZ=+8.0 mm perpendicular drop, got {:?}",
        pp.delta_xyz_mm
    );
    assert!(!pp.summary.is_empty() && pp.agent_snippet.contains("caliper("));

    // Plane-Plane: tower_front <-> tower_back (exact block depth = 18.000 mm)
    let depth_m =
        measure_face_paths(&nominal, "tower_front", "tower_back").expect("tower front..back");
    assert_eq!(depth_m.kind, CaliperKind::PlaneToPlane);
    assert!(
        (depth_m.primary_mm - 18.0).abs() < 0.02,
        "expected 18.000 mm block depth, got {:.4} mm",
        depth_m.primary_mm
    );
    assert!((depth_m.angle_deg.unwrap() - 180.0).abs() < 0.1);

    // Cylinder-Cylinder: mounts[left] <-> mounts[right] AND indexed shorthand mounts[0] <-> mounts[1]
    let cc_named = measure_face_paths(&nominal, "mounts[left]", "mounts[right]")
        .expect("mounts[left]..mounts[right]");
    let cc_idx =
        measure_face_paths(&nominal, "mounts[0]", "mounts[1]").expect("mounts[0]..mounts[1]");
    assert_eq!(cc_named.face_id_a, cc_idx.face_id_a);
    assert_eq!(cc_named.face_id_b, cc_idx.face_id_b);
    assert_eq!(cc_named.kind, CaliperKind::CylinderToCylinder);
    assert!(
        (cc_named.primary_mm - 54.0).abs() < 0.05,
        "expected 54.000 mm mount pitch, got {:.4} mm",
        cc_named.primary_mm
    );
    assert!((cc_named.coaxiality_mm.expect("parallel coaxiality") - 54.0).abs() < 0.05);
    let (da, db) = cc_named.bore_diameters_mm.expect("bore diameters");
    assert!(
        (da - 4.50).abs() < 0.02 && (db - 4.50).abs() < 0.02,
        "expected Ø4.50/Ø4.50 mm M4 clearance bores, got ({da:.3}, {db:.3})"
    );
    assert!(
        (cc_named.wall_clearance_mm.expect("wall clearance") - 49.50).abs() < 0.05,
        "expected 49.50 mm bore-to-bore wall clearance, got {:?}",
        cc_named.wall_clearance_mm
    );

    // Coaxial Cylinder-Cylinder: housing.seat (Ø22.20) <-> bearing.outer_race (Ø22.00)
    let coax = measure_face_paths(&nominal, "housing.seat", "bearing.outer_race")
        .expect("coaxial seat..bearing");
    assert_eq!(coax.kind, CaliperKind::CylinderToCylinder);
    assert!(
        coax.primary_mm < 0.02 && coax.coaxiality_mm.unwrap() < 0.02,
        "expected coaxial offset ~0 mm, got {:.4} mm",
        coax.primary_mm
    );
    assert_eq!(coax.primary_label, "Coaxial offset");
    let (seat_d, race_d) = coax.bore_diameters_mm.expect("coaxial diameters");
    assert!((seat_d - 22.20).abs() < 0.02 && (race_d - 22.00).abs() < 0.02);
    // Nominal radial clearance is 0.100 mm; inscribed-chord tessellation reduces minimum
    // triangle-to-triangle clearance slightly (~0.045 mm), strictly inside (0.02..=0.12 mm).
    assert!(
        (0.02..=0.12).contains(&coax.min_surface_gap_mm),
        "expected tessellated radial bearing fit gap in [0.02, 0.12] mm, got {:.4} mm",
        coax.min_surface_gap_mm
    );

    // Bearing-block with pitch = 48.0 mm:
    // mounts[0] <-> mounts[1] = 48.000 mm, seat <-> mounts[0] = 24.000 mm!
    let mut p48 = BTreeMap::new();
    p48.insert("pitch".into(), 48.0);
    let block48 = build_bearing_block(&p48, None);
    let cc48 =
        measure_face_paths(&block48, "mounts[0]", "mounts[1]").expect("pitch=48 mounts[0]..[1]");
    assert!(
        (cc48.primary_mm - 48.0).abs() < 0.05,
        "expected 48.000 mm pitch, got {:.4} mm",
        cc48.primary_mm
    );
    let seat_to_mount = measure_face_paths(&block48, "seat", "mounts[0]").expect("seat..mounts[0]");
    assert_eq!(seat_to_mount.kind, CaliperKind::CylinderToCylinder);
    assert!(
        (seat_to_mount.primary_mm - 24.0).abs() < 0.05,
        "expected 24.000 mm orthogonal axis pitch, got {:.4} mm",
        seat_to_mount.primary_mm
    );
    assert!((seat_to_mount.angle_deg.unwrap() - 90.0).abs() < 0.2);
    let (sd, md) = seat_to_mount.bore_diameters_mm.unwrap();
    assert!((sd - 22.20).abs() < 0.02 && (md - 4.50).abs() < 0.02);

    // 2. Exact 14.000 mm B-Rep bored block: bottom <-> top = 14.000 mm, mounts[0] <-> mounts[1] = 48.000 mm
    let plate = box_solid(72.0, 32.0, 14.0, "block").expect("14 mm block");
    let plate = add_bore(&plate, BoreSpec::through("mounts[0]", [-24.0, 0.0], 6.0))
        .expect("bore mounts[0]");
    let plate =
        add_bore(&plate, BoreSpec::through("mounts[1]", [24.0, 0.0], 6.0)).expect("bore mounts[1]");
    let plate_mesh = plate.tessellate(0.05);

    let h14 = measure_face_paths(&plate_mesh, "bottom", "top").expect("14 mm block bottom..top");
    assert_eq!(h14.kind, CaliperKind::PlaneToPlane);
    assert!(
        (h14.primary_mm - 14.0).abs() < 0.02,
        "expected exact 14.000 mm block height, got {:.4} mm",
        h14.primary_mm
    );
    assert!((h14.angle_deg.unwrap() - 180.0).abs() < 0.1);

    let b48 = measure_face_paths(&plate_mesh, "mounts[0]", "mounts[1]").expect("14 mm block bores");
    assert_eq!(b48.kind, CaliperKind::CylinderToCylinder);
    assert!(
        (b48.primary_mm - 48.0).abs() < 0.05,
        "expected exact 48.000 mm bore pitch, got {:.4} mm",
        b48.primary_mm
    );
    let (d0, d1) = b48.bore_diameters_mm.unwrap();
    assert!((d0 - 6.0).abs() < 0.02 && (d1 - 6.0).abs() < 0.02);
    assert!((b48.wall_clearance_mm.unwrap() - 42.0).abs() < 0.05);

    // Verify self-measurement is rejected cleanly.
    assert!(measure_faces(&plate_mesh, h14.face_id_a, h14.face_id_a).is_err());

    eprintln!(
        "Caliper oracle metrics: flange_h={:.3}mm, block_h={:.3}mm, pitch54={:.3}mm, pitch48={:.3}mm, seat_to_mount={:.3}mm, coax_gap={:.3}mm",
        pp.primary_mm,
        h14.primary_mm,
        cc_named.primary_mm,
        cc48.primary_mm,
        seat_to_mount.primary_mm,
        coax.min_surface_gap_mm
    );
}

#[test]
fn oracle_cylinder_to_plane_axis_distance_and_wall_clearance() {
    let mesh = build_bearing_block(&BTreeMap::new(), None);

    // Cylinder -> Plane: housing.seat (axis Y at z=32.0, r=11.10) <-> housing.base_bottom (z=0.0)
    let cp = measure_face_paths(&mesh, "housing.seat", "housing.base_bottom")
        .expect("seat..base_bottom");
    assert_eq!(cp.kind, CaliperKind::CylinderToPlane);
    assert_eq!(cp.primary_label, "Axis to plane");
    assert!(
        (cp.primary_mm - 32.0).abs() < 0.05,
        "expected 32.000 mm axis-to-plane distance, got {:.4} mm",
        cp.primary_mm
    );
    let wc = cp.wall_clearance_mm.expect("wall clearance present");
    assert!(
        (wc - (32.0 - 11.10)).abs() < 0.05,
        "expected wall_clearance_mm = 20.900 mm (32.0 - 11.10), got {wc:.4} mm"
    );
    assert!(
        cp.angle_deg.expect("axis-to-plane angle") < 0.5,
        "seat axis should be parallel to base_bottom"
    );
    // Perpendicular drop from seat axis (0, 0, 32) down to base_bottom (0, 0, 0)
    assert!((cp.point_a.z - 32.0).abs() < 0.05 && cp.point_b.z.abs() < 0.05);
    assert!((cp.delta_xyz_mm[2] + 32.0).abs() < 0.05);

    // Reversed Plane -> Cylinder order: housing.base_top (z=8.0) <-> housing.seat (z=32.0, r=11.10)
    let pc = measure_face_paths(&mesh, "housing.base_top", "housing.seat").expect("base_top..seat");
    assert_eq!(pc.kind, CaliperKind::CylinderToPlane);
    assert!(
        (pc.primary_mm - 24.0).abs() < 0.05,
        "expected 24.000 mm axis-to-plane distance, got {:.4} mm",
        pc.primary_mm
    );
    let wc2 = pc.wall_clearance_mm.expect("wall clearance present");
    assert!(
        (wc2 - (24.0 - 11.10)).abs() < 0.05,
        "expected wall_clearance_mm = 12.900 mm (24.0 - 11.10), got {wc2:.4} mm"
    );
    // Delta points from base_top (z=8) UP to seat axis (z=32)
    assert!((pc.point_a.z - 8.0).abs() < 0.05 && (pc.point_b.z - 32.0).abs() < 0.05);
    assert!((pc.delta_xyz_mm[2] - 24.0).abs() < 0.05);

    // Vertical mount bore (axis Z, x=-27, y=0, r=2.25) <-> tower_front plane (y=-9.0)
    let mp = measure_face_paths(&mesh, "mounts[left]", "tower_front")
        .expect("mounts[left]..tower_front");
    assert_eq!(mp.kind, CaliperKind::CylinderToPlane);
    assert!(
        (mp.primary_mm - 9.0).abs() < 0.05,
        "expected 9.000 mm mount-axis to front-plane offset, got {:.4} mm",
        mp.primary_mm
    );
    assert!(
        (mp.wall_clearance_mm.unwrap() - (9.0 - 2.25)).abs() < 0.05,
        "expected 6.750 mm wall clearance, got {:?}",
        mp.wall_clearance_mm
    );

    eprintln!(
        "Cylinder-Plane oracle: seat->bottom={:.3}mm (wall={:.3}mm), top->seat={:.3}mm (wall={:.3}mm), mount->front={:.3}mm (wall={:.3}mm)",
        cp.primary_mm,
        wc,
        pc.primary_mm,
        wc2,
        mp.primary_mm,
        mp.wall_clearance_mm.unwrap()
    );
}

#[test]
fn oracle_headless_png_caliper_overlay_adds_vivid_amber_dimension_line() {
    let mesh = build_bearing_block(&BTreeMap::new(), None);
    let caliper = measure_face_paths(&mesh, "housing.mounts[left]", "housing.mounts[right]")
        .expect("measure bearing-block mount pitch");
    assert!((caliper.primary_mm - 54.0).abs() < 0.05);

    let (w, h) = (640u32, 440u32);
    let mut cam = OrbitCamera::from_bounds(&mesh.bounds);
    cam.set_preset(ViewPreset::Iso, &mesh.bounds);
    let p_a = cam
        .project(caliper.point_a, [0.0, 0.0, w as f32, h as f32])
        .expect("point_a projects inside viewport");
    let p_b = cam
        .project(caliper.point_b, [0.0, 0.0, w as f32, h as f32])
        .expect("point_b projects inside viewport");

    for (theme, bg_color) in [
        ("dark", [0.10, 0.11, 0.13, 1.0]),
        ("light", [0.93, 0.94, 0.96, 1.0]),
    ] {
        let base_opts = HeadlessRenderOpts {
            width: w,
            height: h,
            quad: false,
            preset: ViewPreset::Iso,
            mode: RenderMode::Shaded,
            bg_color,
            ..Default::default()
        };
        let cal_opts = base_opts.clone().with_caliper(caliper.clone());

        let (_, _, base_rgba) = render_mesh_rgba(&mesh, &base_opts).expect("base render");
        let (_, _, cal_rgba) = render_mesh_rgba(&mesh, &cal_opts).expect("caliper render");
        let cal_png = render_mesh_png(&mesh, &cal_opts).expect("caliper png encode");
        assert!(cal_png.len() > 256);
        assert_eq!(&cal_png[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

        let mut added_amber_total = 0usize;
        let mut added_amber_along_line = 0usize;
        let mut changed_total = 0usize;

        for y in 0..h {
            for x in 0..w {
                let i = ((y * w + x) * 4) as usize;
                let pa = [
                    base_rgba[i],
                    base_rgba[i + 1],
                    base_rgba[i + 2],
                    base_rgba[i + 3],
                ];
                let pb = [
                    cal_rgba[i],
                    cal_rgba[i + 1],
                    cal_rgba[i + 2],
                    cal_rgba[i + 3],
                ];
                let diff = (pa[0] as i32 - pb[0] as i32).abs()
                    + (pa[1] as i32 - pb[1] as i32).abs()
                    + (pa[2] as i32 - pb[2] as i32).abs();
                if diff > 25 {
                    changed_total += 1;
                    if is_caliper_amber(pb) && !is_caliper_amber(pa) {
                        added_amber_total += 1;
                        let d_seg = point_to_segment_dist_2d([x as f32, y as f32], p_a, p_b);
                        // Include end-ticks and 3D diamond markers around point_a / point_b.
                        if d_seg <= 32.0 {
                            added_amber_along_line += 1;
                        }
                    }
                }
            }
        }

        eprintln!(
            "Caliper overlay [{theme}]: changed_px={changed_total}, added_amber_total={added_amber_total}, along_line={added_amber_along_line}, proj=({p_a:?} -> {p_b:?})"
        );
        assert!(
            added_amber_total > 200,
            "[{theme}] expected >200 vivid amber pixels added by caliper overlay, got {added_amber_total}"
        );
        assert!(
            added_amber_along_line > 200,
            "[{theme}] expected >200 amber pixels specifically along the projected dimension line, got {added_amber_along_line}"
        );
    }

    // Also verify 2x2 quad sheet PNG with caliper overlay renders cleanly and differs from baseline.
    let quad_base = HeadlessRenderOpts {
        width: 560,
        height: 400,
        quad: true,
        ..Default::default()
    };
    let quad_cal = quad_base.clone().with_caliper(caliper.clone());
    let (_, _, q_base_rgba) = render_mesh_rgba(&mesh, &quad_base).expect("quad base");
    let (_, _, q_cal_rgba) = render_mesh_rgba(&mesh, &quad_cal).expect("quad caliper");
    let quad_added_amber = q_base_rgba
        .as_chunks::<4>()
        .0
        .iter()
        .zip(q_cal_rgba.as_chunks::<4>().0)
        .filter(|(a, b)| is_caliper_amber(**b) && !is_caliper_amber(**a))
        .count();
    assert!(
        quad_added_amber > 300,
        "expected >300 amber caliper pixels across 2x2 quad sheet, got {quad_added_amber}"
    );

    // Also verify ViewportState::set_caliper + CadCompositor live Rune frame integration.
    let mut vp = ViewportState::new(Arc::new(mesh));
    vp.dirty = false;
    vp.set_caliper(Some(caliper));
    assert!(vp.dirty, "set_caliper must mark viewport dirty");
    assert!(vp.caliper.is_some());

    if let Ok(gpu) = rune::render::Gpu::try_with_features(
        rune::render::Gpu::instance(),
        None,
        rune_gpu::Features::IMMEDIATES,
    ) {
        let shared = Arc::new(Mutex::new(vp));
        let mut comp = CadCompositor::<()>::new(Arc::clone(&shared));
        let (cw, ch) = (360u32, 260u32);
        let mut rt = rune::Runtime::new(
            (),
            |_: &(), _: &mut rune::Cx<()>| {
                rune::col()
                    .w_full()
                    .h_full()
                    .child(rune::effect(VIEWPORT_SLOT).key("cad").w_full().h_full())
            },
            (cw as f32, ch as f32),
            rune::Env {
                system_dark: true,
                scale: 1.0,
            },
        );
        let mut ui = rune::render::Renderer::new(&gpu.device, rune::render::OFFSCREEN_FORMAT);
        ui.attach_text(&mut rt.text.atlas);
        let off = rune::render::Offscreen::new(&gpu.device, cw, ch);
        rt.frame(0.0);
        let mut encoder = gpu.device.create_command_encoder(&Default::default());
        let mut f = rune::compose::Frame {
            device: &gpu.device,
            queue: &gpu.queue,
            encoder: &mut encoder,
            target: &off.view,
            format: rune::render::OFFSCREEN_FORMAT,
            size: (off.width, off.height),
            dt: 0.0,
            update_ms: 0.0,
            rt: &mut rt,
            ui: &mut ui,
        };
        comp.render(&mut f);
        off.copy(&mut encoder);
        ui.submit(&gpu.queue, encoder);
        let px = off.read(&gpu.device);
        let comp_amber = px
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|p| is_caliper_amber(**p))
            .count();
        assert!(
            comp_amber > 120,
            "live Rune CadCompositor frame should show vivid amber caliper overlay, got {comp_amber}"
        );
    }
}

fn build_four_stop_topo_mesh() -> (SceneMesh, Arc<Vec<f32>>) {
    let mut mesh = SceneMesh {
        name: "topo_density_panels".into(),
        bounds: Aabb::EMPTY,
        watertight: true,
        ..Default::default()
    };
    let mut scalars = Vec::new();
    // 4 front-facing printed panels covering the 4 topology load-path stops:
    // 0.12 -> dark charcoal slate (#252933)
    // 0.50 -> crisp emerald teal (#2aa198)
    // 0.78 -> warm golden amber (#f0b429)
    // 1.00 -> bright ivory-gold (#fff4c2)
    let panels = [
        (-48.0f32, -26.0f32, 1u32, 0.12f32),
        (-22.0f32, -2.0f32, 2u32, 0.50f32),
        (2.0f32, 22.0f32, 3u32, 0.78f32),
        (26.0f32, 48.0f32, 4u32, 1.00f32),
    ];
    for (x0, x1, face_id, density) in panels {
        let base = mesh.vertices.len() as u32;
        let corners = [
            [x0, -8.0, 4.0],
            [x1, -8.0, 4.0],
            [x1, -8.0, 34.0],
            [x0, -8.0, 34.0],
        ];
        for pos in corners {
            mesh.bounds.include_point(Vec3::from_array(pos));
            mesh.vertices.push(Vertex {
                pos,
                normal: [0.0, -1.0, 0.0],
                color: [0.55, 0.55, 0.55],
                face_id,
                part_id: 1,
                overhang_deg: 0.0,
                diff_tag: DiffTag::Unchanged.as_f32(),
            });
            scalars.push(density);
        }
        mesh.indices
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        for i in 0..4 {
            mesh.edges.push(EdgeSegment {
                a: corners[i],
                b: corners[(i + 1) % 4],
                part_id: 1,
                face_id,
            });
        }
    }
    mesh.parts.push(PartInstance {
        part_id: 1,
        name: "topo_body".into(),
        label: "Topo Body".into(),
        material: "PETG".into(),
        kind: PartKind::Printed,
        color: [0.55, 0.55, 0.55],
        explode_dir: Vec3::ZERO,
        mass_g: 14.0,
        volume_mm3: 7000.0,
        bounds: mesh.bounds,
        watertight: true,
        visible: true,
    });
    (mesh, Arc::new(scalars))
}

#[test]
fn oracle_headless_png_topo_density_load_path_colormap() {
    assert!(RenderMode::TopoDensity.uses_scalar_field());
    assert!((RenderMode::TopoDensity.default_scalar() - 0.5).abs() < 1e-6);

    let (mesh, scalars) = build_four_stop_topo_mesh();

    for (theme, bg_color) in [
        ("dark", [0.10, 0.11, 0.13, 1.0]),
        ("light", [0.93, 0.94, 0.96, 1.0]),
    ] {
        let topo_opts = HeadlessRenderOpts {
            width: 440,
            height: 240,
            quad: false,
            preset: ViewPreset::Front,
            mode: RenderMode::TopoDensity,
            bg_color,
            ..Default::default()
        }
        .with_scalar_field(Arc::clone(&scalars));

        let (w, h, topo_rgba) = render_mesh_rgba(&mesh, &topo_opts).expect("topo rgba");
        let topo_png = render_mesh_png(&mesh, &topo_opts).expect("topo png");
        assert!(topo_png.len() > 256);
        assert_eq!(&topo_png[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        assert!(distinct_luma_count(&topo_rgba) > 18);

        // Verify TopoDensity is distinctly different from Shaded and FeaStress on the same scalar field.
        let shaded_opts = HeadlessRenderOpts {
            mode: RenderMode::Shaded,
            ..topo_opts.clone()
        };
        let fea_opts = HeadlessRenderOpts {
            mode: RenderMode::FeaStress,
            ..topo_opts.clone()
        };
        let (_, _, shaded_rgba) = render_mesh_rgba(&mesh, &shaded_opts).expect("shaded rgba");
        let (_, _, fea_rgba) = render_mesh_rgba(&mesh, &fea_opts).expect("fea rgba");
        let d_shaded = mean_abs_rgb_diff(&topo_rgba, &shaded_rgba);
        let d_fea = mean_abs_rgb_diff(&topo_rgba, &fea_rgba);
        assert!(
            d_shaded > 4.0 && d_fea > 4.0,
            "[{theme}] TopoDensity must be visually distinct: d_shaded={d_shaded:.2}, d_fea={d_fea:.2}"
        );

        let y_lo = h / 4;
        let y_hi = (h * 3) / 4;
        let mut dark_slate_px = 0usize;
        let mut emerald_teal_px = 0usize;
        let mut golden_amber_px = 0usize;
        let mut ivory_gold_px = 0usize;

        for y in y_lo..y_hi {
            for x in 0..w {
                let i = ((y * w + x) * 4) as usize;
                let (r, g, b) = (topo_rgba[i], topo_rgba[i + 1], topo_rgba[i + 2]);
                let shaded_diff = (shaded_rgba[i] as i32 - r as i32).abs()
                    + (shaded_rgba[i + 1] as i32 - g as i32).abs()
                    + (shaded_rgba[i + 2] as i32 - b as i32).abs();
                // 0.00..0.25 dark charcoal slate (#252933) on the left panel (differs from mid-gray Shaded)
                if x < w / 3
                    && shaded_diff > 45
                    && r < 82
                    && g < 88
                    && b < 108
                    && b >= r.saturating_add(4)
                    && r >= 22
                {
                    dark_slate_px += 1;
                }
                // 0.50 crisp emerald teal (#2aa198)
                else if g > r.saturating_add(45)
                    && b > r.saturating_add(35)
                    && g >= 115
                    && b >= 105
                    && (g as i32 - b as i32).abs() < 40
                {
                    emerald_teal_px += 1;
                }
                // 0.78 warm golden amber (#f0b429)
                else if r > g.saturating_add(20)
                    && g > b.saturating_add(65)
                    && r >= 175
                    && g >= 120
                    && b <= 115
                {
                    golden_amber_px += 1;
                }
                // 1.00 bright ivory-gold (#fff4c2)
                else if x > (w * 2) / 3
                    && r >= 205
                    && g >= 195
                    && b >= 145
                    && r > b.saturating_add(18)
                {
                    ivory_gold_px += 1;
                }
            }
        }

        eprintln!(
            "TopoDensity [{theme}]: slate={dark_slate_px}, teal={emerald_teal_px}, amber={golden_amber_px}, ivory={ivory_gold_px}, d_shaded={d_shaded:.2}, d_fea={d_fea:.2}"
        );
        assert!(
            dark_slate_px > 350,
            "[{theme}] expected >350 dark charcoal slate pixels, got {dark_slate_px}"
        );
        assert!(
            emerald_teal_px > 350,
            "[{theme}] expected >350 emerald-teal pixels, got {emerald_teal_px}"
        );
        assert!(
            golden_amber_px > 350,
            "[{theme}] expected >350 golden-amber pixels, got {golden_amber_px}"
        );
        assert!(
            ivory_gold_px > 350,
            "[{theme}] expected >350 ivory-gold pixels, got {ivory_gold_px}"
        );
    }

    // Verify graceful fallback when stress_values is None in TopoDensity mode (defaults to 0.5 teal).
    let none_opts = HeadlessRenderOpts {
        width: 320,
        height: 200,
        quad: false,
        preset: ViewPreset::Front,
        mode: RenderMode::TopoDensity,
        stress_values: None,
        ..Default::default()
    };
    let (nw, nh, nrgba) = render_mesh_rgba(&mesh, &none_opts).expect("topo None fallback");
    let mut fallback_teal = 0usize;
    let mut stray_amber = 0usize;
    for y in (nh / 4)..((nh * 3) / 4) {
        for x in 0..nw {
            let i = ((y * nw + x) * 4) as usize;
            let (r, g, b) = (nrgba[i], nrgba[i + 1], nrgba[i + 2]);
            if g > r.saturating_add(45) && b > r.saturating_add(35) && g >= 115 {
                fallback_teal += 1;
            } else if r > g.saturating_add(25) && g > b.saturating_add(65) && r >= 175 {
                stray_amber += 1;
            }
        }
    }
    assert!(
        fallback_teal > 1000,
        "TopoDensity with None scalar field should default to 0.5 emerald teal, got {fallback_teal}"
    );
    assert_eq!(stray_amber, 0);
}
