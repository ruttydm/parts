#![forbid(unsafe_code)]
use parts_geom::{Aabb, SceneMesh, Vec3};
use parts_geom::{DiffTag, EdgeSegment, FaceMeta, PartInstance, PartKind, SurfaceKind, Vertex};
use parts_view::*;
use rune::compose::{Compositor, Frame};
use std::collections::HashSet;
use std::sync::{Arc, Mutex};

struct QuadMeta {
    normal: [f32; 3],
    color: [f32; 3],
    face_id: u32,
    part_id: u32,
    overhang_deg: f32,
    diff_tag: f32,
}

fn push_quad(mesh: &mut SceneMesh, corners: [[f32; 3]; 4], meta: QuadMeta) {
    let base = mesh.vertices.len() as u32;
    for pos in corners {
        mesh.bounds.include_point(Vec3::from_array(pos));
        mesh.vertices.push(Vertex {
            pos,
            normal: meta.normal,
            color: meta.color,
            face_id: meta.face_id,
            part_id: meta.part_id,
            overhang_deg: meta.overhang_deg,
            diff_tag: meta.diff_tag,
        });
    }
    mesh.indices
        .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    for i in 0..4 {
        mesh.edges.push(EdgeSegment {
            a: corners[i],
            b: corners[(i + 1) % 4],
            part_id: meta.part_id,
            face_id: meta.face_id,
        });
    }
}

fn make_shaded_box_and_occluder_scene() -> SceneMesh {
    let mut mesh = SceneMesh {
        name: "test_cad_studio".into(),
        bounds: Aabb::EMPTY,
        watertight: true,
        ..Default::default()
    };

    // Part 1: Printed pedestal box with multi-angled faces + bright red back plate
    // and vivid blue near plate overlapping along the Front camera ray to verify depth occlusion.
    let (hx, hy, hz) = (24.0f32, 18.0f32, 32.0f32);
    push_quad(
        &mut mesh,
        [[-hx, hy, 0.0], [-hx, hy, hz], [hx, hy, hz], [hx, hy, 0.0]],
        QuadMeta {
            normal: [0.0, -1.0, 0.0],
            color: [0.92, 0.14, 0.14],
            face_id: 1,
            part_id: 1,
            overhang_deg: 0.0,
            diff_tag: DiffTag::Removed.as_f32(),
        },
    );
    // Near BLUE face drawn BEFORE far RED plane below.
    push_quad(
        &mut mesh,
        [
            [-hx, -hy, 0.0],
            [hx, -hy, 0.0],
            [hx, -hy, hz],
            [-hx, -hy, hz],
        ],
        QuadMeta {
            normal: [0.0, -1.0, 0.0],
            color: [0.14, 0.42, 0.94],
            face_id: 2,
            part_id: 1,
            overhang_deg: 0.0,
            diff_tag: DiffTag::Added.as_f32(),
        },
    );
    // Farther RED plane submitted AFTER the near BLUE face (tests true depth-buffer rejection).
    push_quad(
        &mut mesh,
        [
            [-hx * 1.1, hy * 0.6, 2.0],
            [hx * 1.1, hy * 0.6, 2.0],
            [hx * 1.1, hy * 0.6, hz - 2.0],
            [-hx * 1.1, hy * 0.6, hz - 2.0],
        ],
        QuadMeta {
            normal: [0.0, -1.0, 0.0],
            color: [0.95, 0.12, 0.12],
            face_id: 3,
            part_id: 1,
            overhang_deg: 55.0,
            diff_tag: DiffTag::Removed.as_f32(),
        },
    );
    push_quad(
        &mut mesh,
        [[-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz]],
        QuadMeta {
            normal: [0.0, 0.0, 1.0],
            color: [0.72, 0.78, 0.86],
            face_id: 4,
            part_id: 1,
            overhang_deg: 0.0,
            diff_tag: DiffTag::Unchanged.as_f32(),
        },
    );
    push_quad(
        &mut mesh,
        [[hx, -hy, 0.0], [hx, hy, 0.0], [hx, hy, hz], [hx, -hy, hz]],
        QuadMeta {
            normal: [1.0, 0.0, 0.0],
            color: [0.35, 0.68, 0.82],
            face_id: 5,
            part_id: 1,
            overhang_deg: 38.0,
            diff_tag: DiffTag::Unchanged.as_f32(),
        },
    );
    push_quad(
        &mut mesh,
        [
            [-hx, hy, 0.0],
            [-hx, -hy, 0.0],
            [-hx, -hy, hz],
            [-hx, hy, hz],
        ],
        QuadMeta {
            normal: [-1.0, 0.0, 0.0],
            color: [0.42, 0.60, 0.78],
            face_id: 6,
            part_id: 1,
            overhang_deg: 0.0,
            diff_tag: DiffTag::Unchanged.as_f32(),
        },
    );

    let segs = 24usize;
    let cyl_r = 12.0f32;
    let z0 = hz;
    let z1 = hz + 16.0;
    for i in 0..segs {
        let a0 = (i as f32 / segs as f32) * std::f32::consts::TAU;
        let a1 = ((i + 1) as f32 / segs as f32) * std::f32::consts::TAU;
        let (c0, s0) = (a0.cos(), a0.sin());
        let (c1, s1) = (a1.cos(), a1.sin());
        let base = mesh.vertices.len() as u32;
        let pts = [
            ([cyl_r * c0, cyl_r * s0, z0], [c0, s0, 0.0]),
            ([cyl_r * c1, cyl_r * s1, z0], [c1, s1, 0.0]),
            ([cyl_r * c1, cyl_r * s1, z1], [c1, s1, 0.0]),
            ([cyl_r * c0, cyl_r * s0, z1], [c0, s0, 0.0]),
        ];
        for (pos, normal) in pts {
            mesh.bounds.include_point(Vec3::from_array(pos));
            mesh.vertices.push(Vertex {
                pos,
                normal,
                color: [0.76, 0.79, 0.84],
                face_id: 7,
                part_id: 2,
                overhang_deg: 0.0,
                diff_tag: DiffTag::Unchanged.as_f32(),
            });
        }
        mesh.indices
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        mesh.edges.push(EdgeSegment {
            a: [cyl_r * c0, cyl_r * s0, z1],
            b: [cyl_r * c1, cyl_r * s1, z1],
            part_id: 2,
            face_id: 7,
        });
    }

    mesh.parts.push(PartInstance {
        part_id: 1,
        name: "body".into(),
        label: "Body".into(),
        material: "PETG".into(),
        kind: PartKind::Printed,
        color: [0.35, 0.68, 0.82],
        explode_dir: Vec3::new(0.0, 0.0, -10.0),
        mass_g: 24.0,
        volume_mm3: 18000.0,
        bounds: mesh.bounds,
        watertight: true,
        visible: true,
    });
    mesh.parts.push(PartInstance {
        part_id: 2,
        name: "bearing".into(),
        label: "608 Bearing".into(),
        material: "Steel".into(),
        kind: PartKind::Bought {
            sku: "608-2RS".into(),
        },
        color: [0.76, 0.79, 0.84],
        explode_dir: Vec3::new(0.0, 0.0, 22.0),
        mass_g: 12.0,
        volume_mm3: 1500.0,
        bounds: mesh.bounds,
        watertight: true,
        visible: true,
    });

    mesh.faces.push(FaceMeta {
        face_id: 7,
        path: "bearing/outer".into(),
        part_id: 2,
        part_name: "bearing".into(),
        kind: SurfaceKind::Cylinder {
            radius: cyl_r,
            axis: Vec3::Z,
        },
        area_mm2: 1200.0,
        centroid: Vec3::new(0.0, 0.0, (z0 + z1) * 0.5),
        normal: Vec3::X,
        overhang_deg: 0.0,
        min_wall_mm: None,
        color: [0.76, 0.79, 0.84],
        is_bought: true,
        diff: DiffTag::Unchanged,
    });

    mesh
}

fn distinct_luma_count(rgba: &[u8]) -> usize {
    let mut lumas = HashSet::new();
    for px in rgba.as_chunks::<4>().0 {
        let y = ((px[0] as u32 * 54 + px[1] as u32 * 183 + px[2] as u32 * 19) >> 8) as u8;
        lumas.insert(y);
    }
    lumas.len()
}

#[test]
fn headless_single_view_shading_and_depth_occlusion() {
    let mesh = make_shaded_box_and_occluder_scene();

    // 1. Iso view: verify rich 3D lighting (>20 distinct luma values), not all background/black.
    let iso_opts = HeadlessRenderOpts {
        width: 360,
        height: 260,
        quad: false,
        preset: ViewPreset::Iso,
        mode: RenderMode::Shaded,
        ..Default::default()
    };
    let (w, h, rgba) = render_mesh_rgba(&mesh, &iso_opts).expect("iso render succeeds");
    assert_eq!((w, h), (360, 260));
    assert_eq!(rgba.len(), (w * h * 4) as usize);

    let bg_sample = [rgba[0], rgba[1], rgba[2], rgba[3]];
    let non_bg = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .filter(|px| {
            (px[0] as i32 - bg_sample[0] as i32).abs() > 14
                || (px[1] as i32 - bg_sample[1] as i32).abs() > 14
                || (px[2] as i32 - bg_sample[2] as i32).abs() > 14
        })
        .count();
    assert!(
        non_bg > 2500,
        "expected substantial shaded mesh pixels, got {non_bg}"
    );
    assert!(
        rgba.as_chunks::<4>()
            .0
            .iter()
            .any(|px| px[0] > 40 || px[1] > 40 || px[2] > 40),
        "render must not be all black"
    );
    let luma_bins = distinct_luma_count(&rgba);
    assert!(
        luma_bins > 20,
        "expected >20 distinct shaded luma values proving 3D lighting, got {luma_bins}"
    );

    // 2. Front view depth-buffer occlusion test:
    // The near BLUE face (face 2, Y = -18) is drawn BEFORE the far RED plane (face 3, Y = +10.8).
    // With Depth32Float + CompareFunction::Less, the center pixel MUST stay blue (B > R + 40).
    let front_opts = HeadlessRenderOpts {
        width: 320,
        height: 240,
        quad: false,
        preset: ViewPreset::Front,
        mode: RenderMode::Shaded,
        ..Default::default()
    };
    let (fw, fh, frgba) = render_mesh_rgba(&mesh, &front_opts).expect("front render succeeds");
    let cx = fw / 2;
    let cy = (fh as f32 * 0.62) as u32;
    let idx = ((cy * fw + cx) * 4) as usize;
    let [r, g, b, a] = [frgba[idx], frgba[idx + 1], frgba[idx + 2], frgba[idx + 3]];
    assert_eq!(a, 255);
    assert!(
        b > r.saturating_add(40) && b > 80,
        "depth buffer must keep near blue face in front of later-drawn far red plane; center pixel rgba=({r},{g},{b},{a})"
    );
}

#[test]
fn headless_quad_sheet_and_png_encoding() {
    let mesh = make_shaded_box_and_occluder_scene();
    let quad_opts = HeadlessRenderOpts {
        width: 480,
        height: 360,
        quad: true,
        mode: RenderMode::Shaded,
        ..Default::default()
    };
    let (w, h, rgba) = render_mesh_rgba(&mesh, &quad_opts).expect("quad render succeeds");
    assert_eq!((w, h), (480, 360));
    assert_eq!(rgba.len(), (w * h * 4) as usize);

    let luma_bins = distinct_luma_count(&rgba);
    assert!(
        luma_bins > 20,
        "quad sheet should have >20 distinct shaded luma values, got {luma_bins}"
    );

    let half_w = w / 2;
    let half_h = h / 2;
    for (name, x0, y0, x1, y1) in [
        ("Iso TL", 8, 8, half_w - 8, half_h - 8),
        ("Front TR", half_w + 8, 8, w - 8, half_h - 8),
        ("Right BL", 8, half_h + 8, half_w - 8, h - 8),
        ("Top BR", half_w + 8, half_h + 8, w - 8, h - 8),
    ] {
        let corner_i = ((y0 * w + x0) * 4) as usize;
        let bg = [rgba[corner_i], rgba[corner_i + 1], rgba[corner_i + 2]];
        let mut varied = 0usize;
        for y in y0..y1 {
            for x in x0..x1 {
                let i = ((y * w + x) * 4) as usize;
                if (rgba[i] as i32 - bg[0] as i32).abs() > 16
                    || (rgba[i + 1] as i32 - bg[1] as i32).abs() > 16
                    || (rgba[i + 2] as i32 - bg[2] as i32).abs() > 16
                {
                    varied += 1;
                }
            }
        }
        assert!(
            varied > 400,
            "quadrant {name} must render visible shaded geometry, got only {varied} varied pixels"
        );
    }

    let png_bytes = render_mesh_png(&mesh, &quad_opts).expect("png encode succeeds");
    assert!(png_bytes.len() > 128);
    assert_eq!(
        &png_bytes[..8],
        &[137, 80, 78, 71, 13, 10, 26, 10],
        "render_mesh_png must emit valid PNG magic header"
    );
}

#[test]
fn headless_modes_section_and_compositor_frame() {
    let mesh = make_shaded_box_and_occluder_scene();

    for (mode, section, sel) in [
        (RenderMode::DfmOverhang, SectionAxis::None, None),
        (RenderMode::SpatialDiff, SectionAxis::None, Some(2)),
        (RenderMode::Shaded, SectionAxis::Y, Some(4)),
    ] {
        let opts = HeadlessRenderOpts {
            width: 240,
            height: 180,
            quad: false,
            preset: ViewPreset::Iso,
            mode,
            explode: 1.0,
            section_axis: section,
            section_frac: 0.50,
            selected_face: sel,
            ..Default::default()
        };
        let (_, _, rgba) = render_mesh_rgba(&mesh, &opts).expect("mode render succeeds");
        assert!(distinct_luma_count(&rgba) > 15);
    }

    // Exercise CadCompositor inside a real Rune Offscreen frame.
    let Ok(gpu) = rune::render::Gpu::try_with_features(
        rune::render::Gpu::instance(),
        None,
        rune_gpu::Features::IMMEDIATES,
    ) else {
        return;
    };
    let (w, h) = (320u32, 220u32);
    let shared = Arc::new(Mutex::new(ViewportState::new(Arc::new(mesh))));
    let mut comp = CadCompositor::<()>::new(Arc::clone(&shared));
    assert!(comp.animating(), "initial ViewportState starts dirty");

    let mut rt = rune::Runtime::new(
        (),
        |_: &(), _: &mut rune::Cx<()>| {
            rune::col()
                .w_full()
                .h_full()
                .child(rune::effect(VIEWPORT_SLOT).key("cad").w_full().h_full())
        },
        (w as f32, h as f32),
        rune::Env {
            system_dark: true,
            scale: 1.0,
        },
    );
    let mut ui = rune::render::Renderer::new(&gpu.device, rune::render::OFFSCREEN_FORMAT);
    ui.attach_text(&mut rt.text.atlas);
    let off = rune::render::Offscreen::new(&gpu.device, w, h);

    rt.frame(0.0);
    let mut encoder = gpu.device.create_command_encoder(&Default::default());
    let mut f = Frame {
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

    assert!(!comp.animating(), "dirty flag clears after render");
    let rect = shared.lock().unwrap().last_viewport_rect;
    assert!(
        rect[2] > 200.0 && rect[3] > 150.0,
        "last_viewport_rect updated from effect slot: {rect:?}"
    );
    assert!(
        distinct_luma_count(&px) > 20,
        "compositor frame must contain shaded 3D viewport pixels"
    );
}

#[test]
fn headless_spatial_diff_renders_emerald_crimson_and_amber() {
    let mut mesh = SceneMesh {
        name: "test_spatial_diff_tags".into(),
        bounds: Aabb::EMPTY,
        watertight: true,
        ..Default::default()
    };

    // Four side-by-side front-facing panels (same base color so only SpatialDiff shader decides hue):
    // Unchanged (neutral), Added (emerald), Removed (crimson), Shifted (warm amber).
    let panels = [
        (-46.0f32, -26.0f32, 1u32, DiffTag::Unchanged),
        (-22.0f32, -2.0f32, 2u32, DiffTag::Added),
        (2.0f32, 22.0f32, 3u32, DiffTag::Removed),
        (26.0f32, 46.0f32, 4u32, DiffTag::Shifted),
    ];
    for (x0, x1, face_id, tag) in panels {
        push_quad(
            &mut mesh,
            [
                [x0, -8.0, 4.0],
                [x1, -8.0, 4.0],
                [x1, -8.0, 34.0],
                [x0, -8.0, 34.0],
            ],
            QuadMeta {
                normal: [0.0, -1.0, 0.0],
                color: [0.55, 0.55, 0.55],
                face_id,
                part_id: 1,
                overhang_deg: 0.0,
                diff_tag: tag.as_f32(),
            },
        );
    }

    mesh.parts.push(PartInstance {
        part_id: 1,
        name: "diff_panels".into(),
        label: "Diff Panels".into(),
        material: "PETG".into(),
        kind: PartKind::Printed,
        color: [0.55, 0.55, 0.55],
        explode_dir: Vec3::ZERO,
        mass_g: 10.0,
        volume_mm3: 5000.0,
        bounds: mesh.bounds,
        watertight: true,
        visible: true,
    });

    for (label, bg_color) in [
        ("dark", [0.10, 0.11, 0.13, 1.0]),
        ("light", [0.93, 0.94, 0.96, 1.0]),
    ] {
        let opts = HeadlessRenderOpts {
            width: 400,
            height: 240,
            quad: false,
            preset: ViewPreset::Front,
            mode: RenderMode::SpatialDiff,
            bg_color,
            ..Default::default()
        };
        let (w, h, rgba) = render_mesh_rgba(&mesh, &opts).expect("spatial diff render succeeds");
        assert_eq!((w, h), (400, 240));

        let mut emerald_px = 0usize;
        let mut crimson_px = 0usize;
        let mut amber_px = 0usize;
        let mut neutral_panel_px = 0usize;

        // Restrict vertical scan to the panel band (middle of the frame, avoiding bottom-left triad).
        let y_lo = h / 4;
        let y_hi = (h * 3) / 4;
        for y in y_lo..y_hi {
            for x in 0..w {
                let i = ((y * w + x) * 4) as usize;
                let (r, g, b) = (rgba[i], rgba[i + 1], rgba[i + 2]);
                if g > r.saturating_add(60) && g > b.saturating_add(40) && g > 120 {
                    emerald_px += 1;
                } else if r > g.saturating_add(80)
                    && r > b.saturating_add(80)
                    && (g as i32 - b as i32).abs() < 35
                    && r > 140
                {
                    crimson_px += 1;
                } else if r > g.saturating_add(25)
                    && g > b.saturating_add(50)
                    && r > 150
                    && g > 95
                    && b < 110
                {
                    amber_px += 1;
                } else if x < w / 3
                    && (r as i32 - g as i32).abs() < 20
                    && (g as i32 - b as i32).abs() < 20
                    && (80..=215).contains(&r)
                {
                    neutral_panel_px += 1;
                }
            }
        }

        assert!(
            emerald_px > 400,
            "[{label}] expected >400 emerald Added pixels, got {emerald_px}"
        );
        assert!(
            crimson_px > 400,
            "[{label}] expected >400 crimson Removed pixels, got {crimson_px}"
        );
        assert!(
            amber_px > 400,
            "[{label}] expected >400 warm amber Shifted pixels, got {amber_px}"
        );
        assert!(
            neutral_panel_px > 400,
            "[{label}] expected >400 calm neutral Unchanged pixels, got {neutral_panel_px}"
        );
    }
}

#[test]
fn headless_fea_stress_heatmap_renders_cobalt_and_crimson() {
    let mut mesh = SceneMesh {
        name: "test_fea_stress_heatmap".into(),
        bounds: Aabb::EMPTY,
        watertight: true,
        ..Default::default()
    };

    // Three printed panels (low stress = 0.0 cobalt, mid stress = 0.5 lime-emerald,
    // peak stress = 1.0 crimson) plus one bought steel panel (neutral titanium).
    // Set non-zero overhang_deg on the low-stress panel so we verify FEA mode overwrites slot 10!
    let panels = [
        (-46.0f32, -26.0f32, 1u32, 1u32, 85.0f32), // printed low-stress
        (-22.0f32, -2.0f32, 2u32, 1u32, 0.0f32),   // printed mid-stress
        (2.0f32, 22.0f32, 3u32, 1u32, 0.0f32),     // printed peak-stress
        (26.0f32, 46.0f32, 4u32, 2u32, 0.0f32),    // bought hardware (neutral titanium)
    ];
    for (x0, x1, face_id, part_id, overhang_deg) in panels {
        push_quad(
            &mut mesh,
            [
                [x0, -8.0, 4.0],
                [x1, -8.0, 4.0],
                [x1, -8.0, 34.0],
                [x0, -8.0, 34.0],
            ],
            QuadMeta {
                normal: [0.0, -1.0, 0.0],
                color: [0.55, 0.55, 0.55],
                face_id,
                part_id,
                overhang_deg,
                diff_tag: DiffTag::Unchanged.as_f32(),
            },
        );
    }

    mesh.parts.push(PartInstance {
        part_id: 1,
        name: "printed_body".into(),
        label: "Printed Body".into(),
        material: "PETG".into(),
        kind: PartKind::Printed,
        color: [0.55, 0.55, 0.55],
        explode_dir: Vec3::ZERO,
        mass_g: 12.0,
        volume_mm3: 6000.0,
        bounds: mesh.bounds,
        watertight: true,
        visible: true,
    });
    mesh.parts.push(PartInstance {
        part_id: 2,
        name: "steel_pin".into(),
        label: "Steel Pin".into(),
        material: "Steel".into(),
        kind: PartKind::Bought {
            sku: "din6325/d3x16-steel".into(),
        },
        color: [0.76, 0.78, 0.82],
        explode_dir: Vec3::ZERO,
        mass_g: 4.0,
        volume_mm3: 500.0,
        bounds: mesh.bounds,
        watertight: true,
        visible: true,
    });

    // Per-vertex stress values aligned to original `mesh.vertices` indices (4 verts per quad):
    // quad 0 -> 0.0 (cobalt), quad 1 -> 0.5 (lime-emerald), quad 2 -> 1.0 (crimson), quad 3 -> 1.0 (ignored because bought)
    let mut stress = Vec::with_capacity(mesh.vertices.len());
    stress.extend_from_slice(&[0.0; 4]);
    stress.extend_from_slice(&[0.5; 4]);
    stress.extend_from_slice(&[1.0; 4]);
    stress.extend_from_slice(&[1.0; 4]);
    let stress_arc = Arc::new(stress);

    for (label, bg_color) in [
        ("dark", [0.10, 0.11, 0.13, 1.0]),
        ("light", [0.93, 0.94, 0.96, 1.0]),
    ] {
        let opts = HeadlessRenderOpts {
            width: 400,
            height: 240,
            quad: false,
            preset: ViewPreset::Front,
            mode: RenderMode::FeaStress,
            bg_color,
            stress_values: Some(Arc::clone(&stress_arc)),
            ..Default::default()
        };
        let (w, h, rgba) = render_mesh_rgba(&mesh, &opts).expect("FEA stress render succeeds");
        assert_eq!((w, h), (400, 240));

        let mut cobalt_px = 0usize;
        let mut lime_px = 0usize;
        let mut crimson_px = 0usize;
        let y_lo = h / 4;
        let y_hi = (h * 3) / 4;
        for y in y_lo..y_hi {
            for x in 0..w {
                let i = ((y * w + x) * 4) as usize;
                let (r, g, b) = (rgba[i], rgba[i + 1], rgba[i + 2]);
                if b > r.saturating_add(70) && b > g.saturating_add(30) && b > 140 {
                    cobalt_px += 1;
                } else if g > b.saturating_add(70) && g > 130 && r > 70 {
                    lime_px += 1;
                } else if r > g.saturating_add(80)
                    && r > b.saturating_add(80)
                    && (g as i32 - b as i32).abs() < 35
                    && r > 140
                {
                    crimson_px += 1;
                }
            }
        }

        assert!(
            cobalt_px > 400,
            "[{label}] expected >400 deep cobalt low-stress pixels, got {cobalt_px}"
        );
        assert!(
            lime_px > 400,
            "[{label}] expected >400 vibrant lime-emerald mid-stress pixels, got {lime_px}"
        );
        assert!(
            crimson_px > 400,
            "[{label}] expected >400 vivid crimson peak-stress pixels, got {crimson_px}"
        );
    }

    // Verify graceful fallback when stress_values is None in FeaStress mode:
    // all printed panels render low-stress cobalt blue with 0 crimson pixels!
    let none_opts = HeadlessRenderOpts {
        width: 320,
        height: 200,
        quad: false,
        preset: ViewPreset::Front,
        mode: RenderMode::FeaStress,
        stress_values: None,
        ..Default::default()
    };
    let (nw, nh, nrgba) =
        render_mesh_rgba(&mesh, &none_opts).expect("FEA render with None stress succeeds");
    let mut none_cobalt = 0usize;
    let mut none_crimson = 0usize;
    for y in (nh / 4)..((nh * 3) / 4) {
        for x in 0..nw {
            let i = ((y * nw + x) * 4) as usize;
            let (r, g, b) = (nrgba[i], nrgba[i + 1], nrgba[i + 2]);
            if b > r.saturating_add(70) && b > g.saturating_add(30) && b > 140 {
                none_cobalt += 1;
            } else if r > g.saturating_add(80) && r > b.saturating_add(80) && r > 140 {
                none_crimson += 1;
            }
        }
    }
    assert!(
        none_cobalt > 800,
        "FeaStress with stress_values=None should render cobalt blue, got {none_cobalt}"
    );
    assert_eq!(
        none_crimson, 0,
        "FeaStress with stress_values=None must not leak overhang_deg as crimson, got {none_crimson}"
    );
}

fn block(size: [f32; 3], offset: [f32; 3], material: &str) -> SceneMesh {
    let [x, y, z] = size;
    let mut solid = parts_geom::box_solid(x, y, z, "housing")
        .unwrap()
        .translate(offset[0], offset[1], offset[2]);
    solid.material = material.into();
    parts_geom::BRepAssembly::to_scene_mesh("housing", &[solid], 0.1)
}

#[test]
fn rotor_scaling_flutter_and_wgsl() {
    let mesh = block([100., 18., 3.], [0.; 3], "PETG");
    let mut b = PropellerBladeSpec::default();
    let mut air = AeroFluidSpec::default();
    let a = analyze_fsi_aero(&mesh, &air, &b).unwrap();
    let gpu = analyze_fsi_aero_gpu(&mesh, &air, &b).unwrap();
    assert_eq!(gpu.backend, GpuPhysicsCompute::new().backend());
    assert!(
        (a.thrust_n - gpu.thrust_n).abs() < 0.002 * a.thrust_n,
        "{a:?} {gpu:?}"
    );
    assert!(
        a.hover_efficiency_g_per_w > 0.
            && a.tip_deflection_mm > 0.
            && a.pressure_drag_coefficient > 0.
    );
    b.rpm *= 2.;
    let fast = analyze_fsi_aero(&mesh, &air, &b).unwrap();
    assert!((fast.thrust_n / a.thrust_n - 4.).abs() < 0.1);
    assert!((fast.shaft_torque_nm / a.shaft_torque_nm - 4.).abs() < 0.1);
    assert!(a.flutter_margin > 1.);
    air.cruise_mps = a.flutter_speed_mps * 1.1;
    assert_eq!(
        analyze_fsi_aero(&mesh, &air, &b).unwrap().diagnostic,
        Some("#FLUTTER!")
    );
}

#[test]
fn acoustic_propagation_transfer_and_wgsl() {
    let s = AcousticSourceSpec {
        rpm: 60000.,
        helmholtz: Some((10., 100., 5.)),
        ..Default::default()
    };
    let wall = block([1., 80., 80.], [35., 0., -40.], "PETG");
    let a = analyze_acoustics_fdtd(&wall, &s).unwrap();
    assert!(a.probe_pressure_pa[..8].iter().all(|x| *x == 0.));
    assert!(a.probe_pressure_pa.iter().any(|x| x.abs() > 1e-6));
    // A finite baffle can reinforce a tone by diffraction. A sealed barrier
    // must stop every grid path and give strictly greater insertion loss.
    assert!(a.peak_spl_dba_1m.is_finite() && a.insertion_loss_db.abs() > 0.1);
    let sealed = block([1., 300., 300.], [35., 0., -150.], "PETG");
    let silent = analyze_acoustics_fdtd(&sealed, &s).unwrap();
    assert!(silent.insertion_loss_db > 100. && silent.probe_pressure_pa.iter().all(|p| *p == 0.));
    let g = analyze_acoustics_fdtd_gpu(&wall, &s).unwrap();
    assert_eq!(g.backend, GpuPhysicsCompute::new().backend());
    assert!((g.peak_spl_dba_1m - a.peak_spl_dba_1m).abs() < 0.05);
    assert_eq!(a.blade_pass_hz, 3000.);
    assert!((a.helmholtz_hz.unwrap() - 2441.).abs() < 2.);
}

#[test]
fn rf_clearance_at_three_bands() {
    for frequency_ghz in [1.57542, 2.4, 5.] {
        let s = RfAntennaSpec {
            frequency_ghz,
            ..Default::default()
        };
        for material in ["PLA", "6061-T6 aluminum", "PA12-CF", "steel", "copper"] {
            let mesh = block([40., 40., 1.], [0., 0., 3.], material);
            let r = analyze_rf_keepout(&mesh, &s).unwrap();
            if material == "PLA" {
                assert_eq!((r.diagnostic, r.sky_view_percent), (None, 100.));
            } else {
                assert_eq!(r.diagnostic, Some("#RF_BLOCKED!"));
                assert!(r.vswr > 1. && r.sky_view_percent < 25. && r.gain_attenuation_db > 0.);
            }
        }
    }
}

#[test]
fn half_cone_occlusion_and_light_pipe_tir() {
    let spec = OpticalSensorSpec::CameraFov {
        origin: Vec3::ZERO,
        axis: Vec3::Z,
        fov_deg: 90.,
        samples: 4096,
    };
    let clear = analyze_optics(&SceneMesh::default(), &spec).unwrap();
    assert_eq!((clear.occluded_percent, clear.diagnostic), (0., None));
    let bezel = block([20., 40., 2.], [10., 0., 8.], "steel");
    let clip = analyze_optics(&bezel, &spec).unwrap();
    assert_eq!(clip.diagnostic, Some("#FOV_CLIP!"));
    assert!((clip.occluded_percent - 50.).abs() < 0.1);
    assert!(
        clip.offending_faces
            .iter()
            .all(|p| p.starts_with("housing."))
            && !clip.offending_faces.is_empty()
    );
    let pipe = block([4., 4., 30.], [0.; 3], "PMMA");
    let led = OpticalSensorSpec::LedLightPipe {
        origin: Vec3::new(0., 0., -1.),
        axis: Vec3::Z,
        fov_deg: 70.,
        samples: 256,
        pipe_part_id: pipe.parts[0].part_id,
        material: OpticalMaterial::PmmaAcrylic,
        exit_face: None,
    };
    let guided = analyze_optics(&pipe, &led).unwrap();
    assert!(
        guided.tir_count > 0
            && guided.transmission_percent > 40.
            && guided.transmission_percent < 100.
    );
}

#[test]
fn custom_fields_cone_and_ray_pngs() {
    let mesh = block([40., 40., 10.], [0.; 3], "PETG");
    let mut opts = HeadlessRenderOpts {
        width: 320,
        height: 240,
        ..Default::default()
    };
    let field: Vec<_> = mesh.vertices.iter().map(|v| 0.5 + v.pos[0] / 40.).collect();
    opts.set_custom_vertex_scalars(&field);
    let mut images = HashSet::new();
    for mode in [
        RenderMode::MetrologyDev,
        RenderMode::MoldFill,
        RenderMode::OpticsRf,
    ] {
        opts.mode = mode;
        let png = render_mesh_png(&mesh, &opts).unwrap();
        assert!(png.starts_with(b"\x89PNG") && png.len() > 500 && images.insert(png));
    }
    opts.set_ray_overlay(&[([-12., 0., 0.], [15., 0., 10.], [1., 0., 0.])]);
    assert!(images.insert(render_mesh_png(&mesh, &opts).unwrap()));
    opts.set_clearance_cone(Some(ClearanceCone {
        origin: Vec3::ZERO,
        axis: Vec3::Z,
        radius_mm: 15.,
        fov_deg: 90.,
    }));
    assert!(images.insert(render_mesh_png(&mesh, &opts).unwrap()));
}

#[test]
fn offline_review_embeds_safe_mesh_data_and_sidecar_export() {
    let base_mesh = block([20., 20., 10.], [0.; 3], "PETG");
    let head_mesh = block([30., 20., 10.], [0.; 3], "PETG");
    let input = PrPackInput {
        title: "Bore </script><script>unexpected()</script>".into(),
        base_ref: "main".into(),
        head_ref: "revision".into(),
        diff: parts_geom::compute_spatial_diff(&head_mesh, &base_mesh),
        base_mesh,
        head_mesh,
        mass_before_g: 4.,
        mass_after_g: 6.,
        cost_before_eur: 1.,
        cost_after_eur: 1.5,
        check_deltas: vec![PrCheckDelta {
            name: "fit".into(),
            before_pass: true,
            after_pass: false,
        }],
        param_deltas: vec![PrParamDelta {
            name: "width".into(),
            before: "20 mm".into(),
            after: "30 mm".into(),
        }],
        existing_pins: vec![("housing.front".into(), "Recheck \"seat\"\nfit".into())],
    };
    let (page, r) = generate_spatial_pr_html(&input);
    assert_eq!(
        (r.html_bytes, r.mass_delta_g, r.regressions, r.pin_count),
        (page.len(), 2., 1, 1)
    );
    assert!(page.starts_with("<!doctype html>") && page.ends_with("</html>"));
    assert!(!page.contains("http:") && !page.contains("https:") && !page.contains("src="));
    assert_eq!(page.matches("</script>").count(), 2);
    for marker in [
        "<canvas",
        "Spatial Diff",
        "Wireframe",
        "Copy .view.toml pins",
        "Copy parts agent prompt",
        "[[pins]]",
        "navigator.clipboard.writeText",
        "onpointerup",
    ] {
        assert!(page.contains(marker), "{marker}");
    }
    let raw = page
        .split_once("type=\"application/json\">")
        .unwrap()
        .1
        .split_once("</script>")
        .unwrap()
        .0;
    let data = rune::rune_json::parse_owned(raw).unwrap();
    assert_eq!(data["title"].as_str(), Some(input.title.as_str()));
    assert_eq!(
        data["base_mesh"]["indices"].as_array().unwrap().len(),
        3 * r.base_triangles
    );
    assert_eq!(
        data["head_mesh"]["indices"].as_array().unwrap().len(),
        3 * r.head_triangles
    );
    assert_eq!(data["pins"][0][1].as_str(), Some("Recheck \"seat\"\nfit"));
}

#[test]
fn validate_wgsl_even_without_adapter() {
    rune::gpu::register_wgsl_compiler();
    let hooks = rune_gpu::wgsl_hooks::get().expect("installed WGSL parser");
    for shader in [FSI_AERO_WGSL, FDTD_WAVE_WGSL] {
        (hooks.parse_spv)("parts-view v2", shader, false).unwrap();
    }
}
