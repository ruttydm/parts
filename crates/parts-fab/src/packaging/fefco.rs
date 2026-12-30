//! Parametric FEFCO-style blanks. Dimensions are clear inside dimensions.
//! Score allowances use the board caliper. Verify springback and die clearance
//! on a sample of the selected corrugated stock before production.
#![forbid(unsafe_code)]
use super::drawing::{Line, Point, area, disjoint, dxf, edges, simple};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum Flute {
    B,
    E,
}

impl Flute {
    pub fn thickness_mm(self) -> f64 {
        match self {
            Self::B => 3.,
            Self::E => 1.5,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum FefcoStyle {
    F0201,
    F0427,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BoxBlank {
    pub outer_mm: [f64; 3],
    pub outline: Vec<[f64; 2]>,
    pub slots: Vec<Vec<[f64; 2]>>,
    pub creases: Vec<[[f64; 2]; 2]>,
    pub area_mm2: f64,
    pub dxf: String,
}

#[derive(Default)]
struct Net {
    outline: Vec<Point>,
    slots: Vec<Vec<Point>>,
    creases: Vec<Line>,
}

fn slotted(l: f64, w: f64, h: f64, t: f64) -> Net {
    let mut net = Net::default();
    let flap = w / 2.;
    let tab = (0.3 * w).min(35.);
    let mut x = 0.;
    let mut lower = vec![[0., 0.]];
    // Four body panels. Leave a caliper-wide half slot on both sides
    // of each fold. Long flaps meet on the centreline.
    for width in [l, w, l, w] {
        let a = x + t;
        let b = x + width - t;
        lower.extend([[a, 0.], [a, -flap], [b, -flap], [b, 0.]]);
        net.creases
            .extend([[[a, 0.], [b, 0.]], [[a, h], [b, h]], [[x, 0.], [x, h]]]);
        x += width;
    }
    lower.push([x, 0.]);
    net.outline.extend_from_slice(&lower);
    net.outline
        .extend(lower.iter().rev().map(|&[x, y]| [x, h - y]));
    net.outline.extend([[-tab, h - t], [-tab, t]]);
    net
}

fn mailer(l: f64, w: f64, h: f64, t: f64) -> Net {
    let mut net = Net::default();
    let hinge = w + h;
    let end = hinge + w;
    let wing = (w * 0.42).min(h);
    let lip = h - t;
    let rail = h + 2. * t;
    let rim = rail + lip;
    let y0 = 0.36 * w;
    let y1 = 0.64 * w;
    // Trace one half around front dust wing, rolled side with a locking
    // tongue, rear dust wing, lid ear and the chamfered front tuck.
    let side = [
        [0., -h],
        [0., -h + t],
        [-wing + t, -h + t],
        [-wing, -h + 2. * t],
        [-wing, -t],
        [0., -t],
        [0., 0.],
        [-rail, 0.],
        [-rail, t],
        [-rim, t],
        [-rim, y0],
        [-rim - t, y0],
        [-rim - t, y1],
        [-rim, y1],
        [-rim, w - t],
        [-rail, w - t],
        [-rail, w],
        [0., w],
        [0., w + t],
        [-wing, w + t],
        [-wing, hinge - 2. * t],
        [-wing + t, hinge - t],
        [0., hinge - t],
        [0., hinge],
        [0., hinge + t],
        [-lip + t, hinge + t],
        [-lip, hinge + 2. * t],
        [-lip, end - 2. * t],
        [-lip + t, end - t],
        [0., end - t],
        [0., end],
        [t, end],
        [t, end + lip - t],
        [2. * t, end + lip],
    ];
    net.outline.extend(side);
    net.outline
        .extend(side.iter().rev().map(|&[x, y]| [l - x, y]));
    for (origin, dir) in [(0., 1.), (l, -1.)] {
        let map = |x: f64| origin + x * dir;
        for (x, a, b) in [
            (0., -h + t, -t),
            (0., 0., w),
            (-h, 0., w),
            (-rail, t, w - t),
            (0., w + t, hinge - t),
            (0., hinge + t, end - t),
        ] {
            net.creases.push([[map(x), a], [map(x), b]]);
        }
        let (a, b) = (map(t), map(2. * t));
        net.slots
            .push(vec![[a, y0 - t], [b, y0 - t], [b, y1 + t], [a, y1 + t]]);
    }
    for y in [0., w, hinge] {
        net.creases.push([[0., y], [l, y]]);
    }
    net.creases.push([[t, end], [l - t, end]]);
    net
}

pub fn compile_fefco(
    inside_mm: [f64; 3],
    style: FefcoStyle,
    flute: Flute,
) -> Result<BoxBlank, String> {
    let t = flute.thickness_mm();
    if !inside_mm.iter().all(|v| v.is_finite() && *v > 4. * t) {
        return Err("#PACK! board requires each inside dimension > four calipers".into());
    }
    let [a, b, c] = inside_mm;
    let (l, w, h) = (a + t, b + t, c + t);
    let (net, outer_mm) = match style {
        FefcoStyle::F0201 => (slotted(l, w, h, t), [a + 2. * t, b + 2. * t, c + 4. * t]),
        // Two rolled side walls, single floor and lid, doubled front.
        FefcoStyle::F0427 => (
            mailer(l + 2. * t, w + t, h, t),
            [a + 4. * t, b + 3. * t, c + 2. * t],
        ),
    };
    let Net {
        outline,
        slots,
        creases,
    } = net;
    if !simple(&outline)
        || slots.iter().enumerate().any(|(i, s)| {
            !simple(s) || !disjoint(s, &outline) || slots[..i].iter().any(|p| !disjoint(p, s))
        })
    {
        return Err("#PACK! self-intersecting carton blank".into());
    }
    let area_mm2 = area(&outline) - slots.iter().map(|s| area(s)).sum::<f64>();
    let cuts = edges(&outline)
        .chain(slots.iter().flat_map(|s| edges(s)))
        .collect();
    let dxf = dxf(&[("CUT", cuts), ("CREASE", creases.clone())]);
    Ok(BoxBlank {
        outer_mm,
        outline,
        slots,
        creases,
        area_mm2,
        dxf,
    })
}
