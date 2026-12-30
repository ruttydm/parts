//! Declarative geometry in the assembled pose. Verify the default build
//! before returning source. Slider changes require a fresh structural audit.
use super::{Flexure, FlexureKind, FourBar, Point, flexure::HUB_RATIO};
use std::fmt::Write;

fn verified(source: String) -> Result<String, String> {
    let doc = parts_lang::parse_parts(&source, None)?;
    if !doc.unit_errors.is_empty() || !doc.ref_errors.is_empty() {
        return Err(format!(
            "invalid model: {:?} {:?}",
            doc.unit_errors, doc.ref_errors
        ));
    }
    let mesh = parts_lang::build_scene(&doc)?;
    if !mesh.watertight
        || mesh.parts.is_empty()
        || mesh
            .parts
            .iter()
            .any(|p| !p.watertight || !p.volume_mm3.is_finite() || p.volume_mm3 <= 0.)
    {
        return Err("#SOLID! generated geometry failed watertight volume check".into());
    }
    Ok(source)
}

fn slider(s: &mut String, name: &str, v: f64, label: &str) {
    writeln!(
        s,
        "param {name} = {v:.7} mm in {:.7}..{:.7} step {:.7} \"{label}\"",
        0.8 * v,
        1.2 * v,
        0.05 * v
    )
    .unwrap();
}

/// Four bored links on separate Z planes with revolute axes at the pins.
pub fn emit_linkage_parts(bar: &FourBar, theta2: f64) -> Result<String, String> {
    let state = bar.forward(theta2)?;
    let mut s = String::from("parts 4\npart \"Planar four-bar\"\nmaterial = \"PETG\"\n");
    let width = (0.45 * bar.lengths().into_iter().fold(f64::INFINITY, f64::min)).min(12.);
    slider(&mut s, "plate", width / 3., "Plate thickness");
    slider(&mut s, "pin_d", width * 0.4, "Pin bore");
    let pins = [bar.o2, state.a, state.b, bar.o4];
    let names = ["crank", "coupler", "rocker", "base"];
    for (i, &name) in names.iter().enumerate() {
        let (p, q) = (pins[i], pins[(i + 1) % 4]);
        let Point(x, y) = (p + q) * 0.5;
        let length = (q - p).norm();
        let angle = (q - p).angle().to_degrees();
        let half = length / 2.;
        let level = [1, 3, 2, 0][i];
        writeln!(
            s,
            "\npart {name} {{
    left_pin = circle(pin_d) |> translate(-{half:.7} mm, 0 mm)
    right_pin = circle(pin_d) |> translate({half:.7} mm, 0 mm)
    extrude(rounded_rect({:.7} mm, {width:.7} mm, {:.7} mm) - left_pin - right_pin, plate)
    |> rotate(0 deg, 0 deg, {angle:.7} deg)
    |> translate({x:.7} mm, {y:.7} mm, {level} * plate)
}}",
            length + width,
            width * 0.45
        )
        .unwrap();
    }
    for (i, Point(x, y)) in pins.into_iter().enumerate() {
        writeln!(s,"joint pin_{i} = revolute({}, {}, axis: z, origin: ({x:.7} mm, {y:.7} mm, 0 mm), range: -360 deg..360 deg)",names[(i+3)%4],names[i]).unwrap();
    }
    verified(s)
}

fn polygon(points: &[Point]) -> String {
    let list = points
        .iter()
        .map(|Point(x, y)| format!("({x:.7} mm, {y:.7} mm)"))
        .collect::<Vec<_>>()
        .join(", ");
    format!("polygon([{list}])")
}

/// A monolithic spring with a locating dowel. The fixed joint is only for
/// the dowel. A rigid CAD joint across the spring would bypass its compliance.
pub fn emit_flexure_parts(f: &Flexure) -> Result<String, String> {
    let l = f.length_mm;
    let t = f.thickness_mm;
    let b = f.spec.width_mm;
    let mut s = format!(
        "parts 4\npart \"{:?} flexure\"\nmaterial = \"{}\"\n",
        f.spec.kind,
        f.spec.material.label()
    );
    let pad = (0.2 * l).clamp(2., 15.);
    let bore = pad * 0.45;
    slider(&mut s, "blade_width", b, "Blade depth");
    slider(&mut s, "mount_d", bore, "Dowel bore");
    writeln!(
        s,
        "\npart spring {{\n    material \"{}\"",
        f.spec.material.label()
    )
    .unwrap();
    let seat = match f.spec.kind {
        FlexureKind::ParallelStage | FlexureKind::Cartwheel => Point(
            0.,
            -0.5 * (l + pad)
                - if f.spec.kind == FlexureKind::Cartwheel {
                    (0.5 + HUB_RATIO) * l
                } else {
                    0.
                },
        ),
        FlexureKind::CircularNotch => Point(-0.5 * (l + pad), 0.),
        FlexureKind::CrossAxis => Point(0., -0.5 * (l / std::f64::consts::SQRT_2 + pad)),
    };
    writeln!(
        s,
        "    mount = circle(mount_d) |> translate({:.7} mm, {:.7} mm)",
        seat.0, seat.1
    )
    .unwrap();
    match f.spec.kind {
        FlexureKind::ParallelStage => {
            let gap = (0.5 * l).max(2. * pad);
            writeln!(s,"    extrude(rect({:.7} mm, {:.7} mm) - rect({gap:.7} mm, {l:.7} mm) - mount, blade_width)",gap+2.*t,l+2.*pad).unwrap();
        }
        FlexureKind::CircularNotch => {
            let y = (l + t) / 2.;
            writeln!(
                s,
                "    top_cut = circle({l:.7} mm) |> translate(0 mm, {y:.7} mm)
    bottom_cut = circle({l:.7} mm) |> translate(0 mm, -{y:.7} mm)
    extrude(rect({:.7} mm, {:.7} mm) - top_cut - bottom_cut - mount, blade_width)",
                l + 2. * pad,
                l + t
            )
            .unwrap();
        }
        FlexureKind::Cartwheel => {
            let a = 0.5 * t;
            let h = l * HUB_RATIO;
            let r = l + h;
            let side = 2. * (r + pad);
            // Four L-shaped windows leave an unbroken rim, hub and spokes.
            let window = polygon(&[
                Point(h, a),
                Point(r, a),
                Point(r, r),
                Point(a, r),
                Point(a, h),
                Point(h, h),
            ]);
            writeln!(
                s,
                "    ne = {window}
    nw = ne |> rotate(90 deg)
    sw = ne |> rotate(180 deg)
    se = ne |> rotate(270 deg)
    extrude(rect({side:.7} mm, {side:.7} mm) - ne - nw - sw - se - mount, blade_width)"
            )
            .unwrap();
        }
        FlexureKind::CrossAxis => {
            // Two oblique leaves in separate Z bands. Embed the ends in
            // common full-depth pads, keeping the crossover clear.
            let span = l / std::f64::consts::SQRT_2;
            let w = span + 2. * pad;
            let y = -seat.1;
            let blade = l + pad;
            writeln!(
                s,
                "    foot = rect({w:.7} mm, {pad:.7} mm) |> translate(0 mm, -{y:.7} mm)
    head = rect({w:.7} mm, {pad:.7} mm) |> translate(0 mm, {y:.7} mm)
    rising = rect({blade:.7} mm, {t:.7} mm) |> rotate(45 deg)
    falling = rect({blade:.7} mm, {t:.7} mm) |> rotate(-45 deg)
    extrude(foot - mount, 2 * blade_width + 1 mm)
    |> union(extrude(rising, blade_width))
    |> union(extrude(head, 2 * blade_width + 1 mm))
    |> union(extrude(falling, blade_width) |> translate(0 mm, 0 mm, blade_width + 1 mm))"
            )
            .unwrap();
        }
    }
    let Point(x, y) = seat;
    writeln!(
        s,
        "}}\n\npart dowel {{
    material \"Stainless steel\"
    cylinder(mount_d, blade_width)
    |> translate({x:.7} mm, {y:.7} mm, 0 mm)
}}
joint locating_pin = fixed(spring, dowel, origin: ({x:.7} mm, {y:.7} mm, 0 mm))"
    )
    .unwrap();
    verified(s)
}
