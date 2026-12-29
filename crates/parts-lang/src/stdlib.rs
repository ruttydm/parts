//! Offline nominal hardware geometry. Coordinates and sizes are in mm. Threads use
//! their nominal envelopes. Masses are catalog estimates or volume × density.
//! Multi-component SKUs have separate, closed shells in one bought solid.
#![forbid(unsafe_code)]

use parts_geom::{
    Aabb, AnalyticSurface, BRepSolid, BoreSpec, Contour2D, EdgeCurve, PartKind, Profile2D, Vec2,
    Vec3, ops,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::{PI, TAU};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StdMatingFrame {
    pub name: String,
    pub origin: Vec3,
    pub axis: Vec3,
    pub diameter_mm: Option<f32>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StdPartSpec {
    pub name: String,
    pub sku: String,
    pub material: String,
    pub color: [f32; 3],
    pub mass_g: f32,
    pub unit_cost_eur: f32,
    pub dimensions: BTreeMap<String, f32>,
    pub frames: Vec<StdMatingFrame>,
    pub tolerance: Option<String>,
    /// Reserved plug volume, excluded from mass and collision geometry of the receptacle.
    pub clearance_envelope: Option<Aabb>,
}

impl StdPartSpec {
    fn frame(&mut self, name: &str, origin: Vec3, axis: Vec3, diameter_mm: Option<f32>) {
        self.frames.push(StdMatingFrame {
            name: name.into(),
            origin,
            axis,
            diameter_mm,
        });
    }
    fn dims(&mut self, values: &[(&str, f32)]) {
        self.dimensions
            .extend(values.iter().map(|(k, v)| (k.to_string(), *v)));
    }
}

pub const STD_NAMES: [&str; 13] = [
    "std/nema17",
    "std/nema23",
    "std/2020-extrusion",
    "std/mgn12h",
    "std/din912",
    "std/heatset-m3",
    "std/heatset-m4",
    "std/608-2rs",
    "std/6804-2rs",
    "std/gt2-pulley",
    "std/usb-c",
    "std/xt30",
    "std/xt60",
];
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StdHardwareCatalog {
    pub parts: Vec<StdPartSpec>,
}
impl Default for StdHardwareCatalog {
    fn default() -> Self {
        Self {
            parts: list_std_parts(),
        }
    }
}

pub fn list_std_parts() -> Vec<StdPartSpec> {
    STD_NAMES
        .iter()
        .map(|name| {
            resolve_std_part(name, &BTreeMap::new())
                .expect("valid default standard part")
                .1
        })
        .collect()
}

// Join disjoint shells without losing the analytic surfaces or face selectors.
fn append(base: &mut BRepSolid, mut shell: BRepSolid) {
    let v = base.vertices.len() as u32;
    let e = base.edges.len() as u32;
    for vertex in &mut shell.vertices {
        vertex.id += v;
    }
    for edge in &mut shell.edges {
        edge.id += e;
        edge.start += v;
        edge.end += v;
    }
    for face in &mut shell.faces {
        face.id += base.faces.len() as u32;
        face.path = format!("{}.{}", base.name, face.path);
        for coedge in face.loops.iter_mut().flat_map(|l| &mut l.coedges) {
            coedge.edge_id += e;
        }
    }
    base.vertices.extend(shell.vertices);
    base.edges.extend(shell.edges);
    base.faces.extend(shell.faces);
}

// Fuse stacked prisms whose end profiles are strictly nested. The smaller
// end cap becomes the inner loop of the larger one, with shared edge IDs.
fn stack(base: &mut BRepSolid, upper: BRepSolid, upper_is_smaller: bool) {
    let a = base.faces.len() - 1;
    append(base, upper);
    let b = base.faces.len() - 2;
    let (outer, inner) = if upper_is_smaller { (a, b) } else { (b, a) };
    let mut rim = base.faces[inner].loops.remove(0);
    rim.is_outer = false;
    base.faces[outer].loops.push(rim);
    base.faces.remove(inner);
    for (i, f) in base.faces.iter_mut().enumerate() {
        f.id = i as u32;
    }
}

fn ring(name: &str, od: f32, id: f32, h: f32) -> Result<BRepSolid, String> {
    ops::extrude(
        &Profile2D::circle(od).with_hole(Contour2D::circle(Vec2::ZERO, id / 2.).with_name("bore")),
        h,
        name,
    )
}

fn square_mounts(
    mut s: BRepSolid,
    spec: &mut StdPartSpec,
    pitch: f32,
    d: f32,
    depth: f32,
) -> Result<BRepSolid, String> {
    let p = pitch / 2.;
    let z = s.bounds().max.z;
    for (i, xy) in [[-p, -p], [p, -p], [p, p], [-p, p]].into_iter().enumerate() {
        let name = format!("mounts[{i}]");
        s = ops::add_bore(&s, BoreSpec::blind(&name, xy, d, depth))?;
        spec.frame(&name, Vec3::new(xy[0], xy[1], z), Vec3::Z, Some(d));
    }
    spec.dims(&[("mount_pitch_mm", pitch), ("mount_d_mm", d)]);
    Ok(s)
}

// Start from the three chord endpoints and replace the two curved walls and
// their boundary edges by true arcs. The flat is x=2 on a radius 2.5 shaft.
fn d_shaft() -> Result<BRepSolid, String> {
    let mut shaft = ops::extrude(
        &Profile2D::polygon(&[Vec2::new(2., -1.5), Vec2::new(2., 1.5), Vec2::new(-2.5, 0.)]),
        22.,
        "shaft",
    )?;
    for e in &mut shaft.edges {
        let a = shaft.vertices[e.start as usize].pos;
        let b = shaft.vertices[e.end as usize].pos;
        if a.z == b.z && a.x != b.x {
            let center = Vec3::Z.scale(a.z);
            e.curve = EdgeCurve::Circle {
                center,
                axis: Vec3::Z,
                u_axis: a.sub(center).normalize(),
                radius: 2.5,
                full_circle: false,
                sweep_rad: PI - 0.8f32.acos(),
            };
        }
    }
    for f in &mut shaft.faces {
        if let AnalyticSurface::Plane { normal, .. } = f.surface
            && normal.x < 0.
        {
            f.surface = AnalyticSurface::Cylinder {
                origin: Vec3::ZERO,
                axis: Vec3::Z,
                radius: 2.5,
                inward: false,
            };
        }
    }
    Ok(shaft)
}

fn motor(spec: &mut StdPartSpec, large: bool, l: f32) -> Result<BRepSolid, String> {
    let (w, pitch, pilot, shaft, hole) = if large {
        (57.2, 47.14, 38.1, 6.35, 5.2)
    } else {
        (42.3, 31., 22., 5., 3.)
    };
    if l < 10. {
        return Err("motor length must be at least 10 mm".into());
    }
    let mut s = square_mounts(ops::box_solid(w, w, l, &spec.name)?, spec, pitch, hole, 5.)?;
    s = ops::add_boss(&s, "pilot", [0., 0.], pilot, 0., 2.)?;
    if large {
        s = ops::add_boss(&s, "shaft", [0., 0.], shaft, 0., 19.)?;
    } else {
        stack(&mut s, d_shaft()?.translate(0., 0., l + 2.), true);
    }
    spec.sku = format!("{}-{l}", if large { "NEMA23" } else { "NEMA17" });
    spec.mass_g = if large {
        680. * l / 56.
    } else {
        280. * l / 40.
    };
    spec.frame("shaft", Vec3::Z.scale(l + 2.), Vec3::Z, Some(shaft));
    spec.frame("pilot", Vec3::Z.scale(l), Vec3::Z, Some(pilot));
    spec.dims(&[
        ("length_mm", l),
        ("pilot_d_mm", pilot),
        ("shaft_d_mm", shaft),
    ]);
    Ok(s)
}

fn extrusion(spec: &mut StdPartSpec, l: f32) -> Result<BRepSolid, String> {
    let mut points = Vec::new();
    for i in 0..4 {
        for (x, y) in [
            (-10., -10.),
            (-3., -10.),
            (-3., -8.5),
            (-6., -8.5),
            (-6., -7.),
            (-3., -4.),
            (3., -4.),
            (6., -7.),
            (6., -8.5),
            (3., -8.5),
            (3., -10.),
        ] {
            points.push(match i {
                0 => Vec2::new(x, y),
                1 => Vec2::new(-y, x),
                2 => Vec2::new(-x, -y),
                _ => Vec2::new(y, -x),
            });
        }
    }
    let mut p = Profile2D::polygon(&points)
        .with_hole(Contour2D::circle(Vec2::ZERO, 2.1).with_name("m5_tap"));
    for (i, (x, y)) in [(7.8, 7.8), (-7.8, 7.8), (-7.8, -7.8), (7.8, -7.8)]
        .into_iter()
        .enumerate()
    {
        p = p.with_hole(Contour2D::rect(Vec2::new(x, y), 2.4, 2.4).with_name(format!("core[{i}]")));
    }
    spec.sku = format!("2020-T6-{l}");
    spec.dims(&[("length_mm", l), ("tap_drill_mm", 4.2), ("slot_mm", 6.)]);
    spec.frame("mounts[0]", Vec3::Z.scale(l), Vec3::Z, Some(5.));
    ops::extrude(&p, l, &spec.name)
}

fn rail(spec: &mut StdPartSpec, l: f32) -> Result<BRepSolid, String> {
    if !(45.4..=6000.).contains(&l) {
        return Err("MGN12H rail length must be 45.4..6000 mm".into());
    }
    let mut s = ops::box_solid(12., l, 8., &spec.name)?;
    let count = ((l - 20.) / 25.).floor() as usize + 1;
    for i in 0..count {
        let y = (i as f32 - (count - 1) as f32 / 2.) * 25.;
        let mut b = BoreSpec::through(format!("rail[{i}]"), [0., y], 3.5);
        b.counterbore = Some((6., 4.5));
        s = ops::add_bore(&s, b)?;
    }
    // HIWIN MGN12H, section 2-3-12. Clear the rail under the carriage.
    let section = [
        (-13.5, 3.),
        (-6.1, 3.),
        (-6.1, 8.1),
        (6.1, 8.1),
        (6.1, 3.),
        (13.5, 3.),
        (13.5, 13.),
        (-13.5, 13.),
    ]
    .map(|(x, z)| Vec2::new(x, z));
    let block = ops::extrude(&Profile2D::polygon(&section), 45.4, "carriage")?
        .rotate_xyz(90., 0., 0.)
        .translate(0., 22.7, 0.);
    append(&mut s, square_mounts(block, spec, 20., 3., 3.5)?);
    spec.mass_g = 54. + 0.65 * l;
    spec.sku = format!("MGN12H-{l}");
    spec.dims(&[("rail_length_mm", l)]);
    spec.frame("travel", Vec3::Z.scale(13.), Vec3::Y, None);
    Ok(s)
}

fn teeth(count: usize, outer: f32, inner: f32) -> Profile2D {
    let mut points = Vec::new();
    for i in 0..count {
        for (phase, r) in [(0., inner), (0.22, outer), (0.52, outer), (0.74, inner)] {
            let t = TAU * (i as f32 + (phase - 0.22)) / count as f32;
            points.push(Vec2::new(r * t.cos(), r * t.sin()));
        }
    }
    Profile2D::polygon(&points)
}

fn screw(spec: &mut StdPartSpec, d: f32, l: f32) -> Result<BRepSolid, String> {
    let (head, key, socket) = match d {
        2. => (3.8, 1.5, 1.),
        2.5 => (4.5, 2., 1.1),
        3. => (5.5, 2.5, 1.3),
        4. => (7., 3., 2.),
        5. => (8.5, 4., 2.5),
        6. => (10., 5., 3.),
        8. => (13., 6., 4.),
        _ => return Err(format!("unsupported DIN 912 size M{d}")),
    };
    // Build the head upside down so the smaller shank forms a single shell.
    let blank = ops::add_boss(
        &ops::cylinder_solid(head, d, &spec.name)?,
        "shank",
        [0., 0.],
        d,
        0.,
        l,
    )?
    .rotate_xyz(180., 0., 0.)
    .translate(0., 0., l + d);
    let hex: Vec<_> = (0..6)
        .map(|i| Vec2::new(key / 3f32.sqrt(), 0.).rotate(i as f32 * PI / 3.))
        .collect();
    spec.sku = format!("din912/m{d}x{l}");
    spec.dims(&[
        ("size", d),
        ("length_mm", l),
        ("head_d_mm", head),
        ("key_mm", key),
    ]);
    spec.frame("seat", Vec3::Z.scale(l), Vec3::Z.scale(-1.), Some(d));
    ops::cut_pocket(&blank, "socket", &Profile2D::polygon(&hex), socket)
}

fn bearing(spec: &mut StdPartSpec, large: bool) -> Result<BRepSolid, String> {
    let (id, od, h, t, m) = if large {
        (20., 32., 7., 2., 17.)
    } else {
        (8., 22., 7., 2.2, 12.)
    };
    let mut s = ring(&spec.name, od, od - 2. * t, h)?;
    append(&mut s, ring("inner", id + 2. * t, id, h)?);
    for (name, z) in [("front_seal", 0.2), ("back_seal", h - 0.7)] {
        append(
            &mut s,
            ring(name, od - 2. * t - 0.02, id + 2. * t + 0.02, 0.5)?.translate(0., 0., z),
        );
    }
    spec.sku = if large {
        "skf/61804-2rs1"
    } else {
        "skf/608-2rs"
    }
    .into();
    spec.mass_g = m;
    spec.tolerance = Some("ISO 492 Normal (P0)".into());
    spec.dims(&[
        ("id_min_mm", id - if large { 0.010 } else { 0.008 }),
        ("id_max_mm", id),
        ("od_min_mm", od - if large { 0.011 } else { 0.009 }),
        ("od_max_mm", od),
    ]);
    spec.dims(&[("id_mm", id), ("od_mm", od), ("width_mm", h)]);
    spec.frame("shaft", Vec3::ZERO, Vec3::Z, Some(id));
    spec.frame("seat", Vec3::ZERO, Vec3::Z, Some(od));
    Ok(s)
}

fn connector(spec: &mut StdPartSpec, large: bool) -> Result<BRepSolid, String> {
    let (w, h, l, pitch, d) = if large {
        (15.6, 8.1, 16.5, 7.2, 3.5)
    } else {
        (10.2, 5.2, 12., 5., 2.)
    };
    let a = w / 2.;
    let b = h / 2.;
    let outline = [
        (-a, -b),
        (a, -b),
        (a, b - 1.5),
        (a - 1.5, b),
        (-a + 1.5, b),
        (-a, b - 1.5),
    ]
    .map(|(x, y)| Vec2::new(x, y));
    let mut s = ops::extrude(&Profile2D::polygon(&outline), l, &spec.name)?;
    for (name, x) in [("positive", -pitch / 2.), ("negative", pitch / 2.)] {
        s = ops::add_bore(&s, BoreSpec::blind(name, [x, 0.], d + 0.6, l * 0.55))?;
        append(
            &mut s,
            ops::cylinder_solid(d, l * 0.50, &format!("{name}_pin"))?.translate(x, 0., l * 0.45),
        );
        spec.frame(name, Vec3::new(x, 0., l), Vec3::Z, Some(d));
    }
    spec.sku = if large {
        "amass/xt60-m"
    } else {
        "amass/xt30u-m"
    }
    .into();
    spec.mass_g = if large { 3.5 } else { 0.9 };
    spec.dims(&[("pitch_mm", pitch), ("pin_d_mm", d)]);
    Ok(s)
}

/// Resolve a nominal part. DIN 912 accepts numeric `size` (e.g. 2.5 for M2.5).
pub fn resolve_std_part(
    name: &str,
    overrides: &BTreeMap<String, f32>,
) -> Result<(BRepSolid, StdPartSpec), String> {
    let steel = [0.58, 0.61, 0.65];
    let alu = [0.76, 0.79, 0.81];
    let (material, color, density, cost) = match name {
        "std/nema17" | "std/nema23" => (
            "Steel / copper",
            [0.18, 0.2, 0.23],
            0.,
            if name.ends_with("17") { 12.5 } else { 29. },
        ),
        "std/2020-extrusion" => ("Aluminium 6063", alu, 2.7, 1.1),
        "std/mgn12h" => ("Bearing steel", steel, 0., 16.),
        "std/din912" => ("Steel 12.9", steel, 7.85, 0.14),
        "std/heatset-m3" | "std/heatset-m4" => (
            "CW614N brass",
            [0.85, 0.67, 0.25],
            8.47,
            if name.ends_with('3') { 0.14 } else { 0.19 },
        ),
        "std/608-2rs" | "std/6804-2rs" => (
            "Bearing steel / NBR",
            steel,
            0.,
            if name.contains("608") { 2.4 } else { 5.8 },
        ),
        "std/gt2-pulley" => ("Aluminium 6061", alu, 2.7, 2.5),
        "std/usb-c" => ("Stainless steel / LCP", steel, 0., 0.65),
        "std/xt30" | "std/xt60" => ("PA / brass", [0.98, 0.72, 0.05], 0., 0.85),
        _ => return Err(format!("#REF! unknown standard part '{name}'")),
    };
    for (k, v) in overrides {
        let ok = match name {
            "std/mgn12h" => matches!(
                k.as_str(),
                "rail_length_mm" | "rail_length" | "length" | "length_mm"
            ),
            "std/din912" => matches!(k.as_str(), "size" | "length_mm" | "length"),
            "std/nema17" | "std/nema23" | "std/2020-extrusion" => {
                matches!(k.as_str(), "length_mm" | "length")
            }
            _ => false,
        };
        if !ok || !v.is_finite() || *v < 0.01 || *v > 100000. {
            return Err(format!("invalid {name} override {k}={v}"));
        }
    }
    let length = |default| {
        overrides
            .get("length_mm")
            .or_else(|| overrides.get("length"))
            .copied()
            .unwrap_or(default)
    };
    let mut spec = StdPartSpec {
        name: name.into(),
        sku: name.into(),
        material: material.into(),
        color,
        mass_g: 0.,
        unit_cost_eur: cost,
        dimensions: BTreeMap::new(),
        frames: Vec::new(),
        tolerance: None,
        clearance_envelope: None,
    };
    spec.frame("origin", Vec3::ZERO, Vec3::Z, None);
    spec.frame(
        "axis",
        Vec3::ZERO,
        if name == "std/mgn12h" {
            Vec3::Y
        } else {
            Vec3::Z
        },
        None,
    );
    let mut s = match name {
        "std/nema17" => motor(&mut spec, false, length(40.))?,
        "std/nema23" => motor(&mut spec, true, length(56.))?,
        "std/2020-extrusion" => {
            spec.unit_cost_eur *= length(100.) / 100.;
            extrusion(&mut spec, length(100.))?
        }
        "std/mgn12h" => rail(
            &mut spec,
            overrides
                .get("rail_length_mm")
                .or_else(|| overrides.get("rail_length"))
                .copied()
                .unwrap_or(length(150.)),
        )?,
        "std/din912" => screw(
            &mut spec,
            *overrides.get("size").unwrap_or(&3.),
            length(12.),
        )?,
        "std/heatset-m3" | "std/heatset-m4" => {
            // hardware-packs/core-metric/ruthex-rx-*.toml
            let (id, od, l, pilot) = if name.ends_with('3') {
                (3., 4.6, 5.7, 4.)
            } else {
                (4., 6.3, 8.1, 5.6)
            };
            spec.sku = format!("ruthex/rx-m{id}x{l}");
            spec.dims(&[
                ("pilot_bore_mm", pilot),
                ("min_depth_mm", l + 1.),
                ("od_mm", od),
                ("id_mm", id),
                ("length_mm", l),
            ]);
            spec.frame("pilot", Vec3::ZERO, Vec3::Z, Some(pilot));
            ops::extrude(
                &teeth(24, od / 2., od / 2. - 0.2)
                    .with_hole(Contour2D::circle(Vec2::ZERO, id / 2.).with_name("thread")),
                l,
                name,
            )?
        }
        "std/608-2rs" | "std/6804-2rs" => bearing(&mut spec, name.contains("6804"))?,
        "std/gt2-pulley" => {
            let mut s = ops::cylinder_solid(16., 1., name)?;
            stack(
                &mut s,
                ops::extrude(&teeth(20, 6.11, 5.35), 7., "teeth")?.translate(0., 0., 1.),
                true,
            );
            stack(
                &mut s,
                ops::cylinder_solid(16., 1., "flange")?.translate(0., 0., 8.),
                false,
            );
            stack(
                &mut s,
                ops::cylinder_solid(12., 7., "hub")?.translate(0., 0., 9.),
                true,
            );
            s = ops::add_bore(&s, BoreSpec::through("bore", [0., 0.], 5.))?;
            spec.sku = "gt2/20t-5mm".into();
            spec.dims(&[("teeth", 20.), ("pitch_mm", 2.), ("bore_mm", 5.)]);
            spec.frame("bore", Vec3::ZERO, Vec3::Z, Some(5.));
            s
        }
        "std/usb-c" => {
            let p = Profile2D::rounded_rect(9., 3.26, 1.5).with_hole(
                Contour2D::rounded_rect(Vec2::ZERO, 8.4, 2.56, 1.25).with_name("socket"),
            );
            let mut s = ops::extrude(&p, 7.5, name)?;
            append(&mut s, ops::box_solid(6.6, 0.7, 6., "tongue")?);
            spec.clearance_envelope = Some(Aabb {
                min: Vec3::new(-6.5, -3.5, 7.5),
                max: Vec3::new(6.5, 3.5, 30.),
            });
            spec.frame("plug", Vec3::Z.scale(7.5), Vec3::Z, None);
            spec.mass_g = 0.8;
            spec.sku = "usb/type-c-receptacle".into();
            s
        }
        _ => connector(&mut spec, name.ends_with("60"))?,
    };
    let volume = s.tessellate(0.03).parts[0].volume_mm3;
    if !volume.is_finite() || volume <= 0. {
        return Err(format!("#SOLID! invalid volume for {name}"));
    }
    if density > 0. {
        spec.mass_g = volume * density / 1000.;
    }
    let size = s.bounds().size();
    spec.dims(&[
        ("width_mm", size.x),
        ("depth_mm", size.y),
        ("height_mm", size.z),
    ]);
    s = s.with_meta(
        &spec.name,
        material,
        PartKind::Bought {
            sku: spec.sku.clone(),
        },
        color,
        Vec3::Z,
        spec.mass_g * 1000. / volume,
    );
    for f in &mut s.faces {
        if f.path.contains("_seal.") {
            f.color = [0.12, 0.13, 0.14];
        } else if f.path.contains("_pin.") {
            f.color = [0.89, 0.64, 0.15];
        } else if f.path.contains(".shaft") || f.path.contains(".pilot") {
            f.color = steel;
        }
    }
    Ok((s, spec))
}
