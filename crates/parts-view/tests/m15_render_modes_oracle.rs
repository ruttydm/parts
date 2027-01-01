#![forbid(unsafe_code)]

use parts_geom::{BRepAssembly, SceneMesh, box_solid};
use parts_view::{HeadlessRenderOpts, RenderMode, ViewPreset, render_mesh_png};
use std::io::Cursor;

const MODES: [RenderMode; 4] = [
    RenderMode::BuckleWhirl,
    RenderMode::TribologyContact,
    RenderMode::OrbitalRadiation,
    RenderMode::MagneticPlasma,
];
const WIDTH: usize = 320;
const HEIGHT: usize = 200;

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
        width: WIDTH as u32,
        height: HEIGHT as u32,
        preset: ViewPreset::Front,
        mode,
        ..Default::default()
    };
    opts.set_custom_vertex_scalars(values);
    let png = render_mesh_png(mesh, &opts).unwrap();
    let mut reader = png::Decoder::new(Cursor::new(png)).read_info().unwrap();
    let mut rgba = vec![0; WIDTH * HEIGHT * 4];
    let frame = reader.next_frame(&mut rgba).unwrap();
    assert_eq!((frame.width, frame.height), (opts.width, opts.height));
    assert_eq!(frame.color_type, png::ColorType::Rgba);
    assert_eq!(frame.bit_depth, png::BitDepth::Eight);
    assert_eq!(frame.buffer_size(), rgba.len());
    rgba
}

fn rgb(image: &[u8], x: usize, y: usize) -> [u8; 3] {
    let i = (WIDTH * y + x) * 4;
    [image[i], image[i + 1], image[i + 2]]
}

fn check_palette(mode: RenderMode, image: &[u8]) {
    // Sample just inside the edges (roughly t = 0.05 and 0.96), clear of the contours.
    let low = rgb(image, 88, 100);
    let mid = rgb(image, 120, 100);
    let high = rgb(image, 152, 100);
    let [lr, lg, lb] = low;
    let [mr, mg, mb] = mid;
    let [hr, hg, hb] = high;
    let expected = match mode {
        RenderMode::BuckleWhirl => {
            lb > lg && lg > lr && mr > mg && mg > mb && hr > 180 && hr > hb && hb > hg
        }
        RenderMode::TribologyContact => {
            lg > lb && lb > lr && mr > mg && mg > mb && hr > 180 && hg > hb && hg < 90
        }
        RenderMode::OrbitalRadiation => {
            // The 295 K reference lies just past the midpoint at (295 - 120) / 300.
            let [r, g, b] = rgb(image, 126, 100);
            assert!(g > b && b > r, "295 K reference {:?}", [r, g, b]);
            lb > lg && lg > lr && mg > mb && mb > mr && hr > hg && hg > hb && hb > 100
        }
        RenderMode::MagneticPlasma => {
            let cyan = rgb(image, 116, 100);
            let magenta = rgb(image, 127, 100);
            assert!(cyan[1] > 170 && cyan[2] > 170, "plasma cyan {cyan:?}");
            assert!(
                magenta[0] > 170 && magenta[2] > 150 && magenta[1] < 90,
                "plasma magenta {magenta:?}"
            );
            lb > lr && lr > lg && mb > mr && mb > mg && hr > 180 && hg > 170 && hb > 120
        }
        _ => unreachable!(),
    };
    assert!(expected, "{mode:?} ramp {low:?} to {mid:?} to {high:?}");
}

#[test]
fn continuum_ramps_are_distinct_and_context_matches_mold_fill() {
    let mesh = fixture();
    // Interpolate across the left box from x = -32 to -2. The right box is unsimulated.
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
        check_palette(mode, image);

        // Compare only the interior of the simulated front face.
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

        // Include edges and antialiasing in the exact RGBA comparison of the context.
        for y in 0..HEIGHT {
            let right = (y * WIDTH + WIDTH / 2) * 4..(y + 1) * WIDTH * 4;
            assert!(
                image[right.clone()] == mold[right],
                "{mode:?} context row {y}"
            );
        }
        let context = rgb(image, 200, 100);
        let min = *context.iter().min().unwrap();
        let max = *context.iter().max().unwrap();
        assert!(min > 45 && max - min < 40, "{mode:?} context {context:?}");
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
