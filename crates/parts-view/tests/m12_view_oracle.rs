#![forbid(unsafe_code)]

use parts_geom::{BRepAssembly, SceneMesh, box_solid};
use parts_view::{
    HeadlessRenderOpts, LBM_D3Q19_WGSL, RenderMode, ViewPreset, render_mesh_png,
    validate_compute_wgsl_on_gpu,
};
use std::io::Cursor;

const MODES: [RenderMode; 6] = [
    RenderMode::EmField,
    RenderMode::MpmDamage,
    RenderMode::MultiphaseSeal,
    RenderMode::BatteryThermal,
    RenderMode::CompressibleMach,
    RenderMode::DurabilityRisk,
];

fn render(mesh: &SceneMesh, opts: &HeadlessRenderOpts) -> Vec<u8> {
    let png = render_mesh_png(mesh, opts).unwrap();
    let mut reader = png::Decoder::new(Cursor::new(png)).read_info().unwrap();
    let mut rgba = vec![0; 320 * 200 * 4];
    let frame = reader.next_frame(&mut rgba).unwrap();
    assert_eq!((frame.width, frame.height), (320, 200));
    assert_eq!(frame.color_type, png::ColorType::Rgba);
    assert_eq!(frame.bit_depth, png::BitDepth::Eight);
    assert_eq!(frame.buffer_size(), rgba.len());
    rgba
}

fn rgb(image: &[u8], x: usize, y: usize) -> &[u8] {
    let i = (320 * y + x) * 4;
    &image[i..i + 3]
}

fn difference(a: &[u8], b: &[u8]) -> u8 {
    a.iter().zip(b).map(|(x, y)| x.abs_diff(*y)).max().unwrap()
}

#[test]
fn frontier_pngs_show_distinct_fields_and_neutral_context() {
    let sample = box_solid(30., 10., 30., "sample")
        .unwrap()
        .translate(-17., 0., 0.);
    let context = box_solid(30., 10., 30., "context")
        .unwrap()
        .translate(17., 0., 0.);
    let mesh = BRepAssembly::to_scene_mesh("fixture", &[sample, context], 0.1);
    // The same ramp in every view isolates differences in the colormaps.
    let values: Vec<_> = mesh
        .vertices
        .iter()
        .map(|v| {
            if v.part_id == mesh.parts[0].part_id {
                (v.pos[0] + 32.) / 30.
            } else {
                -1.
            }
        })
        .collect();
    let mut opts = HeadlessRenderOpts {
        width: 320,
        height: 200,
        preset: ViewPreset::Front,
        ..Default::default()
    };
    let shaded = render(&mesh, &opts);
    opts.set_custom_vertex_scalars(&values);
    opts.mode = RenderMode::MoldFill;
    let mold = render(&mesh, &opts);
    let mut images = vec![(RenderMode::Shaded, shaded)];
    for mode in MODES {
        assert!(mode.uses_scalar_field());
        assert_eq!(mode.default_scalar(), 0.);
        opts.mode = mode;
        let image = render(&mesh, &opts);

        // Stay inside the two front faces, away from outlines, grid and triad.
        let low = rgb(&image, 94, 100);
        let high = rgb(&image, 146, 100);
        assert!(
            difference(low, high) > 60,
            "{mode:?} lacks a field gradient: {low:?} to {high:?}"
        );
        for (other, reference) in &images {
            let changed = (76..124)
                .flat_map(|y| (92..148).map(move |x| (x, y)))
                .filter(|&(x, y)| difference(rgb(&image, x, y), rgb(reference, x, y)) > 20)
                .count();
            assert!(
                changed > 1000,
                "{mode:?} vs {other:?}: only {changed} changed pixels"
            );
        }
        for y in 80..120 {
            for x in 180..220 {
                let slate = rgb(&image, x, y);
                assert_eq!(slate, rgb(&mold, x, y), "{mode:?} context at {x},{y}");
                let min = *slate.iter().min().unwrap();
                let max = *slate.iter().max().unwrap();
                assert!(min > 45 && max - min < 40, "{mode:?} context {slate:?}");
            }
        }
        images.push((mode, image));
    }
    opts.set_custom_vertex_scalars(&[]);
    for mode in MODES {
        opts.mode = mode;
        assert!(
            render(&mesh, &opts) == images[0].1,
            "{mode:?} without data must fall back to Shaded"
        );
    }
}

#[test]
fn compute_validation_checks_each_requested_entry_and_recovers_after_errors() {
    let compiled = validate_compute_wgsl_on_gpu(LBM_D3Q19_WGSL, &["main"]).unwrap();
    assert_eq!(compiled, !rune::gpu_adapters().is_empty());
    assert!(validate_compute_wgsl_on_gpu("@compute fn broken(", &["broken"]).is_err());
    assert!(validate_compute_wgsl_on_gpu(LBM_D3Q19_WGSL, &["main", "missing"]).is_err());
    let multi = r#"
        // @group(0) @binding(0) var<uniform> ignored: u32;
        @binding(1) @group(0) var<storage, read_write> data: array<u32>;
        @compute @workgroup_size(1) fn first() { data[0] = 1u; }
        @compute @workgroup_size(1) fn second() { data[0] = 2u; }
    "#;
    assert_eq!(
        validate_compute_wgsl_on_gpu(multi, &["first", "second"]),
        Ok(compiled)
    );
}
