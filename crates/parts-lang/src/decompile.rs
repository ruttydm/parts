//! Reconstruct editable stock and recognized machining operations. STEP recognition
//! is lossy: assumptions and skipped operations are recorded in the source.
#![forbid(unsafe_code)]
use crate::{build_scene, parse_parts};
use parts_geom::{
    Aabb, FeatureKind as Kind, RecognizedFeature, SceneMesh, StepFeatureReport, Vec3,
    inspect_step_features, load_universal_step_bytes,
};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, fmt::Write, fs, path::Path};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DecompileOptions {
    pub title: Option<String>,
    pub material: Option<String>,
    pub printer: Option<String>,
    /// Recommended for report-only input. The recognizer does not store stock bounds.
    pub bounds: Option<Aabb>,
    pub source_file: Option<String>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DecompileReport {
    pub source: String,
    pub bounds: Aabb,
    pub recognized_features: usize,
    pub warnings: Vec<String>,
}

fn inferred_bounds(report: &StepFeatureReport) -> Aabb {
    let mut b = Aabb::EMPTY;
    for f in &report.features {
        let a = f.axis.normalize();
        let r = f.counterbore_diameter_mm.or(f.diameter_mm).unwrap_or(0.) / 2.;
        let h = f.depth_mm.unwrap_or(0.) / 2.;
        let extent = |v: f32| v.abs() * h + (1. - v * v).max(0.).sqrt() * r;
        let delta = Vec3::new(extent(a.x), extent(a.y), extent(a.z));
        b.include_point(f.centroid.sub(delta));
        b.include_point(f.centroid.add(delta));
    }
    let center = b.center();
    let mut size = b.size();
    let pad = |d: f32| {
        if d <= 0.001 {
            10.
        } else if report.datums == 0 {
            d + 4.
        } else {
            d
        }
    };
    size = Vec3::new(pad(size.x), pad(size.y), pad(size.z));
    Aabb {
        min: center.sub(size.scale(0.5)),
        max: center.add(size.scale(0.5)),
    }
}
fn clean(s: &str) -> String {
    s.replace(['"', '\n', '\r', '\\'], " ")
}
fn mm(v: f32) -> String {
    let n = if v.abs() < 0.00005 { 0. } else { v };
    let text = format!("{n:.4}");
    let trimmed = text.trim_end_matches('0');
    if trimmed.ends_with('.') {
        format!("{trimmed}0 mm")
    } else {
        format!("{trimmed} mm")
    }
}
fn bore(f: &RecognizedFeature) -> bool {
    matches!(
        f.kind,
        Kind::ThroughBore | Kind::BlindBore | Kind::Counterbore
    )
}

#[derive(Default)]
struct Parameters(Vec<(String, f32)>);
impl Parameters {
    fn add(&mut self, stem: &str, value: f32) -> String {
        let mut count = 0;
        for (name, v) in &self.0 {
            if name == stem || name.starts_with(&format!("{stem}_")) {
                if (*v - value).abs() < 0.0005 {
                    return name.clone();
                }
                count += 1;
            }
        }
        let name = if count == 0 {
            stem.to_string()
        } else {
            format!("{stem}_{}", count + 1)
        };
        self.0.push((name.clone(), value));
        name
    }
}

// Bore coordinates follow the same orthonormal plane frame as ops::add_bore.
struct Plane {
    axis: &'static str,
    at: [f32; 2],
    span: f32,
    margin: f32,
    rotation: &'static str,
    delta: Vec3,
}
fn plane(f: &RecognizedFeature, b: Aabb) -> Option<Plane> {
    let p = f.centroid;
    let a = f.axis;
    let d = p.sub(b.min).min(b.max.sub(p));
    let s = b.size();
    let (axis, at, span, margin, rotation, delta) = if a.z.abs() > 0.999 {
        (
            if a.z > 0. { "z" } else { "-z" },
            [p.x, p.y * a.z.signum()],
            s.z,
            d.x.min(d.y),
            "",
            Vec3::Z,
        )
    } else if a.y.abs() > 0.999 {
        (
            if a.y > 0. { "y" } else { "-y" },
            [p.x, -p.z * a.y.signum()],
            s.y,
            d.x.min(d.z),
            " |> rotate(-90 deg, 0 deg, 0 deg)",
            Vec3::Y,
        )
    } else if a.x.abs() > 0.999 {
        (
            if a.x > 0. { "x" } else { "-x" },
            [p.y, p.z * a.x.signum()],
            s.x,
            d.y.min(d.z),
            " |> rotate(0 deg, 90 deg, 0 deg)",
            Vec3::X,
        )
    } else {
        return None;
    };
    Some(Plane {
        axis,
        at,
        span,
        margin,
        rotation,
        delta,
    })
}
fn coaxial(a: &RecognizedFeature, b: &RecognizedFeature) -> bool {
    a.axis.dot(b.axis).abs() > 0.999 && a.centroid.sub(b.centroid).cross(a.axis).len() < 0.05
}
fn translation(p: Vec3) -> String {
    if p.len() < 0.00005 {
        String::new()
    } else {
        format!(" |> translate({}, {}, {})", mm(p.x), mm(p.y), mm(p.z))
    }
}
fn pocket_bounds(mesh: &SceneMesh, f: &RecognizedFeature) -> Option<Aabb> {
    let mut b = Aabb::EMPTY;
    for v in &mesh.vertices {
        if v.part_id == f.part_id && f.face_ids.contains(&v.face_id) {
            b.include_point(Vec3::from_array(v.pos));
        }
    }
    b.is_valid().then_some(b)
}

// Recognition filters out partial cylinders. Recover an outside edge fillet
// only when four full-height, equally sized quarter cylinders touch the stock
// extrema in separate corners. Interior pockets and cylindrical bores are excluded.
fn corner_radius(mesh: &SceneMesh) -> Option<f32> {
    let b = mesh.bounds;
    let mut corners = [None; 4];
    let mut face_bounds = BTreeMap::new();
    for v in &mesh.vertices {
        face_bounds
            .entry(v.face_id)
            .or_insert(Aabb::EMPTY)
            .include_point(Vec3::from_array(v.pos));
    }
    for f in &mesh.faces {
        let parts_geom::SurfaceKind::Cylinder { radius, axis } = f.kind else {
            continue;
        };
        if axis.z.abs() < 0.999 || radius <= 0.001 {
            continue;
        }
        let Some(fb) = face_bounds.get(&f.face_id) else {
            continue;
        };
        let size = fb.size();
        let tol = 0.02;
        if (size.z - b.size().z).abs() > tol
            || (size.x - radius).abs() > tol
            || (size.y - radius).abs() > tol
        {
            continue;
        }
        let right = (fb.max.x - b.max.x).abs() < tol;
        let back = (fb.max.y - b.max.y).abs() < tol;
        if (right || (fb.min.x - b.min.x).abs() < tol) && (back || (fb.min.y - b.min.y).abs() < tol)
        {
            corners[usize::from(right) + 2 * usize::from(back)] = Some(radius);
        }
    }
    let r = corners[0]?;
    corners
        .iter()
        .all(|v| v.is_some_and(|x| (x - r).abs() < 0.001))
        .then_some(r)
}

pub fn decompile_step_features(
    report: &StepFeatureReport,
    opts: &DecompileOptions,
) -> DecompileReport {
    generate(report, opts, None)
}
fn generate(
    report: &StepFeatureReport,
    opts: &DecompileOptions,
    mesh: Option<&SceneMesh>,
) -> DecompileReport {
    let mut warnings = Vec::new();
    let bounds = opts.bounds
        .filter(|b| b.size().to_array().iter().all(|v| v.is_finite() && *v > 0.001))
        .unwrap_or_else(|| {
            warnings.push("Stock bounds estimated from feature locations and extents. Verify before machining.".into());
            inferred_bounds(report)
        });
    let size = bounds.size();
    let center = bounds.center();
    let filename = opts
        .source_file
        .as_deref()
        .unwrap_or("in-memory STEP feature report");
    let title = opts.title.as_deref().unwrap_or("Recovered STEP");
    let material = opts.material.as_deref().unwrap_or("PETG");
    let printer = opts.printer.as_deref().unwrap_or("Bambu Lab P1S");
    let mut source = format!(
        "parts 3\npart \"{}\"\nmaterial = \"{}\"\nprinter = \"{}\"\n\n# Source: {}\n# {} recognized features. Stock and machining sequence inferred.\n",
        clean(title),
        clean(material),
        clean(printer),
        clean(filename),
        report.features.len()
    );
    let mut params = Parameters::default();
    params.add("width", size.x);
    params.add("depth", size.y);
    params.add("height", size.z);
    let mut rules = String::from("must watertight(body)\nmust wall >= 1.2 mm\n");
    let mut operations = String::new();
    let mut extras = String::new();
    let mut bores: Vec<_> = report
        .features
        .iter()
        .filter(|f| bore(f) && f.diameter_mm.is_some_and(|d| d > 0.001 && d.is_finite()))
        .collect();
    bores.sort_by(|a, b| b.diameter_mm.unwrap().total_cmp(&a.diameter_mm.unwrap()));
    let mut drilled: Vec<&RecognizedFeature> = Vec::new();
    let mut sleeves = Vec::new();
    let primary = bores
        .first()
        .map(|f| f.part_id)
        .or_else(|| report.features.first().map(|f| f.part_id));
    let mut stock_h = String::from("height");
    let mut bosses = String::new();

    for (i, &f) in bores.iter().enumerate() {
        let d = f.diameter_mm.unwrap();
        let Some(p) = plane(f, bounds) else {
            warnings.push(format!(
                "{}: oblique bore {} requires a local workplane",
                f.path,
                mm(d)
            ));
            continue;
        };
        let outer = f.counterbore_diameter_mm.unwrap_or(d);
        if outer / 2. > p.margin - 0.0001 {
            warnings.push(format!(
                "{}: bore {} intersects the stock edge",
                f.path,
                mm(d)
            ));
            continue;
        }

        if let Some((index, &parent)) = drilled
            .iter()
            .enumerate()
            .find(|(_, other)| coaxial(f, other))
        {
            let seat = parent.diameter_mm.unwrap();
            if (seat - d).abs() < 0.001 {
                warnings.push(format!(
                    "{}: coincident through holes share one cut",
                    f.path
                ));
                continue;
            }
            // An assembly may contain a race inside a housing. Keep the smaller
            // bore on its own part so the two cuts do not destroy one another.
            let shell = report.features.iter().find(|g| {
                g.part_id == f.part_id
                    && g.kind == Kind::BossOrShaft
                    && coaxial(f, g)
                    && g.diameter_mm.is_some_and(|od| od > d && od < seat)
            });
            let od = shell.and_then(|g| g.diameter_mm).unwrap_or((d + seat) / 2.);
            if let Some(g) = shell {
                sleeves.push(g);
            }
            let h = f.depth_mm.unwrap_or(p.span).min(p.span);
            let start = f.centroid.sub(p.delta.scale(h / 2.));
            let diameter = params.add("sleeve_id", d);
            let outer = params.add("sleeve_od", od);
            let length = params.add("sleeve_length", h);
            writeln!(extras,
                "\npart sleeve_{} {{\n    extrude(circle({outer}) - circle({diameter}), {length}){}{}\n}}",
                i+1, p.rotation, translation(start)
            ).unwrap();
            let gap = seat - od;
            writeln!(
                rules,
                "must fit(sleeve_{} in body.hole_{}, gap: {:.4}..{:.4} mm)",
                i + 1,
                index + 1,
                (gap - 0.02).max(0.),
                gap + 0.02
            )
            .unwrap();
            warnings.push(format!(
                "{}: inferred a separate concentric sleeve and diametral clearance",
                f.path
            ));
            continue;
        }
        let diameter = params.add(
            if (d - bores[0].diameter_mm.unwrap()).abs() < 0.0005 {
                "bore_main_d"
            } else {
                "mount_hole_d"
            },
            d,
        );
        let depth = if f.kind == Kind::BlindBore {
            params.add(
                "blind_depth",
                f.depth_mm.unwrap_or(p.span / 2.).min(p.span * 0.999),
            )
        } else {
            "through".to_string()
        };
        let mut cb = String::new();
        if let Some(head) = f.counterbore_diameter_mm.filter(|v| *v > d) {
            // The reported area sums both cylindrical walls. depth_mm is
            // the small cylinder's length, excluding the head recess.
            let h = (f.area_mm2 / std::f32::consts::PI - d * f.depth_mm.unwrap_or(0.)) / head;
            let h = if h > 0.001 && h < p.span {
                h
            } else {
                warnings.push(format!("{}: counterbore depth estimated", f.path));
                p.span / 4.
            };
            cb = format!(
                ", counterbore: ({}, {})",
                params.add("counterbore_d", head),
                params.add("counterbore_depth", h)
            );
        }
        let name = format!("hole_{}", drilled.len() + 1);
        writeln!(
            operations,
            "    {name} = bore({diameter}, at: ({}, {}), axis: {}, depth: {depth}{cb})",
            mm(p.at[0]),
            mm(p.at[1]),
            p.axis
        )
        .unwrap();
        writeln!(rules, "must wall_around(body.{name}) >= 1.2 mm").unwrap();
        drilled.push(f);
    }

    for (i, f) in report.features.iter().enumerate() {
        match f.kind {
            Kind::Pocket => {
                let local = mesh.and_then(|m| pocket_bounds(m, f));
                let Some(depth) = f.depth_mm.filter(|d| *d > 0.001 && *d < size.z) else {
                    warnings.push(format!("{}: no usable pocket depth", f.path));
                    continue;
                };
                let side = f.area_mm2.sqrt();
                let (w, h) = local
                    .map(|b| (b.size().x, b.size().y))
                    .unwrap_or((side, side));
                let pos = local.map(|b| b.center()).unwrap_or(f.centroid).sub(center);
                if f.axis.z < 0.999
                    || w <= 0.001
                    || h <= 0.001
                    || w + 2. * pos.x.abs() >= size.x
                    || h + 2. * pos.y.abs() >= size.y
                    || drilled.iter().any(|g| {
                        g.axis.z.abs() > 0.999 && {
                            let c = g.centroid.sub(center).sub(pos);
                            (c.x.abs() - w / 2.)
                                .max(0.)
                                .hypot((c.y.abs() - h / 2.).max(0.))
                                <= g.counterbore_diameter_mm.or(g.diameter_mm).unwrap() / 2.
                        }
                    })
                {
                    warnings.push(format!(
                        "{}: pocket boundary ambiguous or intersects a cut",
                        f.path
                    ));
                    continue;
                }
                let pw = params.add("pocket_width", w);
                let ph = params.add("pocket_depth", h);
                let cut = params.add("pocket_cut", depth);
                writeln!(
                    operations,
                    "    pocket_{} = pocket(rect({pw}, {ph}) |> translate({}, {}), {cut})",
                    i + 1,
                    mm(pos.x),
                    mm(pos.y)
                )
                .unwrap();
                warnings.push(format!(
                    "{}: rectangular pocket inferred from floor",
                    f.path
                ));
            }
            Kind::BossOrShaft if !sleeves.contains(&f) => {
                let (Some(d), Some(h), Some(p)) = (f.diameter_mm, f.depth_mm, plane(f, bounds))
                else {
                    warnings.push(format!(
                        "{}: missing shaft dimensions or unsupported axis",
                        f.path
                    ));
                    continue;
                };
                if d <= 0.001 || h <= 0.001 || h > p.span + 0.001 || d / 2. > p.margin + 0.001 {
                    warnings.push(format!("{}: shaft outside stock", f.path));
                    continue;
                }
                let x = f.centroid.x;
                let y = f.centroid.y;
                let diameter = params.add("boss_d", d);
                let length = params.add("boss_height", h);
                if Some(f.part_id) == primary
                    && p.delta == Vec3::Z
                    && (f.centroid.z + h / 2. - bounds.max.z).abs() < 0.02
                    && h < size.z - 0.01
                    && (stock_h == "height" || stock_h == format!("height - {length}"))
                {
                    stock_h = format!("height - {length}");
                    writeln!(
                        bosses,
                        "    boss_{} = boss(at: ({}, {}), od: {diameter}, bore: 0 mm, h: {length})",
                        i + 1,
                        mm(x),
                        mm(y)
                    )
                    .unwrap();
                } else {
                    writeln!(
                        extras,
                        "\npart shaft_{} {{\n    cylinder({diameter}, {length}){}{}\n}}",
                        i + 1,
                        p.rotation,
                        translation(f.centroid.sub(p.delta.scale(h / 2.)))
                    )
                    .unwrap();
                    warnings.push(format!(
                        "{}: separate shaft inferred, verify assembly interference",
                        f.path
                    ));
                }
            }
            _ => {}
        }
    }
    let round = if let Some(radius) = mesh.and_then(corner_radius) {
        let parameter = params.add("corner_radius", radius);
        format!(" |> fillet({parameter})")
    } else {
        String::new()
    };
    for warning in &warnings {
        writeln!(source, "# Review: {}", clean(warning)).unwrap();
    }
    source.push('\n');
    for (name, value) in params.0 {
        writeln!(source, "param {name} = {}", mm(value)).unwrap();
    }
    let offset = translation(Vec3::new(center.x, center.y, bounds.min.z));
    writeln!(source,
        "\npart body {{\n    box(width, depth, {stock_h}){round}{offset}\n{bosses}{operations}}}\n{extras}\n{rules}"
    ).unwrap();
    DecompileReport {
        source,
        bounds,
        recognized_features: report.features.len(),
        warnings,
    }
}

pub fn decompile_step_file(
    path: &Path,
    opts: &DecompileOptions,
) -> Result<DecompileReport, String> {
    let bytes = fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let name = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("Imported STEP");
    let mesh = load_universal_step_bytes(&bytes, name)?;
    let mut options = opts.clone();
    options.bounds = Some(mesh.bounds);
    options.title.get_or_insert_with(|| name.into());
    options.source_file = Some(path.display().to_string());
    let features = inspect_step_features(&mesh);
    let result = generate(&features, &options, Some(&mesh));
    let doc = parse_parts(&result.source, None)?;
    if !doc.unit_errors.is_empty() || !doc.ref_errors.is_empty() {
        return Err(format!(
            "invalid reconstructed features: {:?} {:?}",
            doc.unit_errors, doc.ref_errors
        ));
    }
    let built = build_scene(&doc)?;
    if !built.watertight {
        return Err("#SOLID! reconstructed geometry is not watertight".into());
    }
    for (a, b) in mesh
        .bounds
        .size()
        .to_array()
        .into_iter()
        .zip(built.bounds.size().to_array())
    {
        if a <= 0. || (a - b).abs() >= a * 0.02 {
            return Err("#APPROX! reconstructed envelope differs by at least 2%".into());
        }
    }
    let recovered = inspect_step_features(&built);
    for feature in features.features.iter().filter(|f| bore(f)) {
        for diameter in [feature.diameter_mm, feature.counterbore_diameter_mm]
            .into_iter()
            .flatten()
        {
            if !recovered.features.iter().any(|f| {
                bore(f)
                    && coaxial(feature, f)
                    && [f.diameter_mm, f.counterbore_diameter_mm]
                        .into_iter()
                        .flatten()
                        .any(|d| (d - diameter).abs() < 0.001)
            }) {
                return Err(format!(
                    "#APPROX! could not reproduce {} bore at {}",
                    mm(diameter),
                    feature.path
                ));
            }
        }
    }
    Ok(result)
}
