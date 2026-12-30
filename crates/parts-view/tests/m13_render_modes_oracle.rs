#![forbid(unsafe_code)]

use parts_geom::{BRepAssembly, SceneMesh, box_solid};
use parts_view::{HeadlessRenderOpts, RenderMode, ViewPreset, render_mesh_png};
use std::io::Cursor;

const MODES: [RenderMode; 3] = [
    RenderMode::SafetyCompliance,
    RenderMode::EnvCorrosion,
    RenderMode::MetalFabRisk,
];

fn fixture() -> SceneMesh {
    let sample = box_solid(30., 10., 30., "sample")
        .unwrap()
        .translate(-17., 0., 0.);
    let context = box_solid(30., 10., 30., "context")
        .unwrap()
        .translate(17., 0., 0.);
    BRepAssembly::to_scene_mesh("fixture", &[sample, context], 0.1)
}

fn render(mesh: &SceneMesh, mode: RenderMode, values: &[f32]) -> Vec<u8> {
    let mut opts = HeadlessRenderOpts {
        width: 320,
        height: 200,
        preset: ViewPreset::Front,
        mode,
        ..Default::default()
    };
    opts.set_custom_vertex_scalars(values);
    let png = render_mesh_png(mesh, &opts).unwrap();
    let mut reader = png::Decoder::new(Cursor::new(png)).read_info().unwrap();
    let mut rgba = vec![0; 320 * 200 * 4];
    let frame = reader.next_frame(&mut rgba).unwrap();
    assert_eq!((frame.width, frame.height), (320, 200));
    assert_eq!(frame.color_type, png::ColorType::Rgba);
    assert_eq!(frame.bit_depth, png::BitDepth::Eight);
    assert_eq!(frame.buffer_size(), rgba.len());
    rgba
}

fn rgb(image: &[u8], x: usize, y: usize) -> [u8; 3] {
    let i = (320 * y + x) * 4;
    [image[i], image[i + 1], image[i + 2]]
}

#[test]
fn risk_ramps_are_distinct_and_unsimulated_parts_match_mold_fill() {
    let mesh = fixture();
    // The sample spans x = -32..-2. The second box has no simulated vertices.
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
    let mold = render(&mesh, RenderMode::MoldFill, &values);
    let images = MODES.map(|mode| render(&mesh, mode, &values));
    for (i, image) in images.iter().enumerate() {
        let mode = MODES[i];
        assert!(mode.uses_scalar_field());
        assert_eq!(mode.default_scalar(), 0.);

        // Check the direction of each ramp and its warm middle, inside the front face.
        let low = rgb(image, 92, 100);
        let mid = rgb(image, 120, 100);
        let high = rgb(image, 149, 100);
        let [r, g, b] = mid;
        assert!(r > g && g > b, "{mode:?} midpoint {mid:?}");
        let [r, g, b] = low;
        let [hot_r, hot_g, hot_b] = high;
        let expected = match mode {
            RenderMode::SafetyCompliance => g > r && b > r && hot_r > 180 && hot_g < 80,
            RenderMode::EnvCorrosion => g > r && g > b && hot_r > hot_b && hot_b > hot_g,
            RenderMode::MetalFabRisk => b > g && g > r && hot_r > hot_g && hot_g > 100,
            _ => unreachable!(),
        };
        assert!(expected, "{mode:?} ramp {low:?} to {mid:?} to {high:?}");

        // Exclude the grid, outlines and triad from the pairwise comparison.
        for (j, other) in images[..i].iter().enumerate() {
            let columns = 92..148;
            let rows = 76..124;
            let area = columns.len() * rows.len();
            let changed = rows
                .flat_map(|y| columns.clone().map(move |x| (x, y)))
                .filter(|&(x, y)| {
                    rgb(image, x, y)
                        .into_iter()
                        .zip(rgb(other, x, y))
                        .any(|(a, b)| a.abs_diff(b) > 20)
                })
                .count();
            assert!(
                changed > area / 2,
                "{mode:?} vs {:?}: {changed}/{area} pixels",
                MODES[j]
            );
        }
        for y in 80..120 {
            for x in 180..220 {
                let context = rgb(image, x, y);
                assert_eq!(context, rgb(&mold, x, y), "{mode:?} context at {x},{y}");
                let min = *context.iter().min().unwrap();
                let max = *context.iter().max().unwrap();
                assert!(min > 45 && max - min < 40, "{mode:?} context {context:?}");
            }
        }
    }
}

#[test]
fn missing_fields_fall_back_to_shaded() {
    let mesh = fixture();
    let shaded = render(&mesh, RenderMode::Shaded, &[]);
    for mode in MODES {
        assert!(render(&mesh, mode, &[]) == shaded, "{mode:?}");
    }
}
