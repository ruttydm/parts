#![forbid(unsafe_code)]
//! Generators can start with a preset instead of an existing CAD document.
use super::{
    Assessment, V4Args, V4Result,
    inputs::{declarations, finite},
    load_model_for_cli, prepare,
};
use parts_geom::{Contour2D, Vec2, Vec3, clone_repair::*, metamaterial::*};
use parts_lang::{V7Declarations, V7MustRule};
use parts_sim::linkage::*;
use serde_json::{Value, json};
use std::path::Path;

pub(super) fn run(verb: &str, args: &V4Args) -> V4Result {
    if verb == "clone" {
        return clone_scan(args);
    }
    let preset = args.file.as_str();
    let known = match verb {
        "linkage" => matches!(
            preset,
            "demo"
                | "demo-four-bar"
                | "four_bar"
                | "six_bar"
                | "flexure_stage"
                | "flexure_notch"
                | "flexure_cross"
        ),
        _ => matches!(
            preset,
            "auxetic"
                | "auxetic_reentrant"
                | "auxetic_chiral"
                | "phononic"
                | "phononic_bragg"
                | "phononic_helmholtz"
                | "thermal"
                | "thermal_aniso"
        ),
    };
    let decl = if known {
        V7Declarations::default()
    } else {
        let (doc, _, _) = load_model_for_cli(preset, &Default::default())?;
        declarations(&doc)?
    };
    if verb == "linkage" {
        let fallback = if known && !preset.starts_with("demo") {
            preset
        } else {
            "four_bar"
        };
        linkage(args, &decl, fallback)
    } else {
        let kind = decl
            .metamaterial
            .as_ref()
            .and_then(|d| d.kind.as_deref())
            .unwrap_or(preset);
        meta(args, &decl, kind)
    }
}

fn emit(args: &V4Args, source: String, mut data: Value, summary: String) -> V4Result {
    let doc = parts_lang::parse_parts(&source, None)?;
    declarations(&doc)?;
    let mesh = parts_lang::build_scene(&doc)?;
    if mesh.parts.is_empty()
        || !mesh.watertight
        || mesh
            .parts
            .iter()
            .any(|p| !p.watertight || p.volume_mm3 <= 0.)
    {
        return Err("#SOLID! replacement did not compile to a closed solid".into());
    }
    args.write("--emit", &source)?;
    data["watertight"] = json!(true);
    data["bodies"] = json!(mesh.parts.len());
    data["emit"] = json!(args.get("--emit"));
    data["parts_source"] = json!(source);
    Assessment::new((), summary, data).finish()
}

fn linkage(args: &V4Args, decl: &V7Declarations, fallback: &str) -> V4Result {
    let d = decl.linkage.as_ref();
    let kind = args
        .get("--kind")
        .or_else(|| d.and_then(|v| v.kind.as_deref()))
        .unwrap_or(fallback);
    if matches!(kind, "four_bar" | "six_bar") {
        // Millimetre/radian coupler poses from the independent linkage oracle.
        let poses = [
            (22.60793939676187, 25.524573304591467, 1.1520836461770396),
            (15.905313526767406, 34.041008629038416, 0.8586474009449736),
            (-1.4823283368427997, 23.18634453550461, 0.9070943982923638),
            (5.164727326446654, 8.71568974278199, 1.362657400022476),
        ];
        let mut min = d.and_then(|v| v.min_transmission_deg).unwrap_or(40.);
        for rule in &decl.must_rules {
            if let V7MustRule::Transmission { min_deg } = *rule {
                min = min.max(min_deg);
            }
        }
        let options = SynthesisOptions {
            classification: Some(Grashof::CrankRocker),
            workspace: Some((Point(-120., -120.), Point(120., 120.))),
            min_transmission_deg: Some(min),
            ..Default::default()
        };
        let fit = synthesize_burmester(&poses, options)?;
        let angle = fit.input_angles[0];
        let bar = fit.mechanism;
        let mut source = emit_linkage_parts(&bar, angle)?;
        let audit = if kind == "six_bar" {
            extend_watt(&mut source, bar, angle)?
        } else {
            fit.transmission
        };
        let margin = audit.margin_deg();
        let mut data = json!({"kind":kind,"poses":poses,"lengths_mm":bar.lengths(),"transmission_deg":margin,"full_rotation":audit.full_rotation,
            "assumption":"Four reference coupler poses, in mm and radians"});
        if audit.diagnostic().is_some() || margin < min {
            data["diagnostics"] = json!(["#BINDING! full rotation or transmission margin missed"]);
        }
        return emit(
            args,
            source,
            data,
            format!("{kind} · {margin:.2}° transmission margin"),
        );
    }
    let mut spec = match kind {
        "flexure_stage" => FlexureSpec::new(
            FlexureKind::ParallelStage,
            FlexureMaterial::Pa12,
            4.,
            1.,
            10.,
        ),
        "flexure_notch" => FlexureSpec::new(
            FlexureKind::CircularNotch,
            FlexureMaterial::Ti6Al4V,
            1_f64.to_radians(),
            1000.,
            8.,
        ),
        "flexure_cross" => FlexureSpec::new(
            FlexureKind::CrossAxis,
            FlexureMaterial::Ti6Al4V,
            10_f64.to_radians(),
            1000.,
            8.,
        ),
        k => return Err(format!("unknown --kind {k}")),
    };
    if let Some(sf) = d.and_then(|v| v.min_sf) {
        spec.min_safety_factor = sf;
    }
    if let Some(k) = d.and_then(|v| v.target_stiffness_n_mm) {
        // Rotary presets convert linear stiffness at a 10 mm lever arm.
        spec.target_stiffness = if spec.kind == FlexureKind::ParallelStage {
            k
        } else {
            k * 100.
        };
    }
    let f = synthesize_flexure(spec)?;
    let unit = if spec.kind == FlexureKind::ParallelStage {
        "N/mm"
    } else {
        "N mm/rad"
    };
    emit(
        args,
        emit_flexure_parts(&f)?,
        json!({"kind":kind,"stiffness":f.stiffness,"stiffness_unit":unit,"safety_factor":f.safety_factor,
        "peak_stress_mpa":f.peak_stress_mpa,"length_mm":f.length_mm,"thickness_mm":f.thickness_mm}),
        format!(
            "{kind} · {:.3} {unit} · SF {:.2}",
            f.stiffness, f.safety_factor
        ),
    )
}

// A Watt dyad picks up the midpoint of the rocker and returns to the
// input ground pivot. Each of the two new links has its own Z plane.
fn extend_watt(source: &mut String, base: FourBar, angle: f64) -> Result<Transmission, String> {
    let g = (base.o4 - base.o2).norm();
    let length = 0.75 * (g + base.rocker * 0.25);
    let six = SixBar {
        base,
        drive: SixBarDrive::Watt(Point(base.rocker / 2., 0.)),
        ground: base.o2,
        connecting: length,
        output: length,
        branch: Branch::Left,
    };
    let audit = six.audit(720)?;
    let state = six.forward(angle)?;
    *source = source.replace("Planar four-bar", "Watt six-bar");
    let offset = source
        .find("part rocker {")
        .ok_or("missing generated rocker")?;
    let pos = source[offset..]
        .find(" - left_pin")
        .ok_or("missing rocker profile")?;
    source.insert_str(offset + pos, " - circle(pin_d)");
    for (name, p, q, z) in [
        ("drive_link", state.pickup, state.pin, 4),
        ("output_link", state.pin, six.ground, 5),
    ] {
        let Point(x, y) = (p + q) * 0.5;
        let theta = (q - p).angle().to_degrees();
        let h = length / 2.;
        source.push_str(&format!("
part {name} {{
    left_pin = circle(pin_d) |> translate(-{h:.7} mm, 0 mm)
    right_pin = circle(pin_d) |> translate({h:.7} mm, 0 mm)
    extrude(rounded_rect({length:.7} mm + 3 * plate, 3 * plate, plate) - left_pin - right_pin, plate)
    |> rotate(0 deg, 0 deg, {theta:.7} deg)
    |> translate({x:.7} mm, {y:.7} mm, {z} * plate)
}}
"));
    }
    for (i, (a, b, Point(x, y))) in [
        ("rocker", "drive_link", state.pickup),
        ("drive_link", "output_link", state.pin),
        ("output_link", "base", six.ground),
    ]
    .into_iter()
    .enumerate()
    {
        source.push_str(&format!("joint watt_{i} = revolute({a}, {b}, axis: z, origin: ({x:.7} mm, {y:.7} mm, 0 mm), range: -360 deg..360 deg)\n"));
    }
    Ok(audit)
}

fn meta(args: &V4Args, decl: &V7Declarations, kind: &str) -> V4Result {
    let d = decl.metamaterial.as_ref();
    if args.get("--poisson").is_some() && !kind.starts_with("auxetic") {
        return Err("--poisson requires auxetic".into());
    }
    if args.get("--stopband-hz").is_some() && !kind.starts_with("phononic") {
        return Err("--stopband-hz requires phononic".into());
    }
    let (mesh, mut data, summary) = match kind {
        "auxetic" | "auxetic_reentrant" | "auxetic_chiral" => {
            let mut s = AuxeticSpec::default();
            if kind == "auxetic_chiral" {
                s.kind = AuxeticKind::AntiTetrachiral;
            }
            if args.get("--poisson").is_some() || d.is_some_and(|v| v.target_poisson.is_some()) {
                let target = finite(
                    args,
                    "--poisson",
                    d.and_then(|v| v.target_poisson).unwrap_or_default(),
                )?;
                if !(-1.0..0.0).contains(&target) {
                    return Err("expected -1 <= --poisson < 0".into());
                }
                // Invert the solver's analytical cell law, then verify the
                // actual response from the independent periodic frame solve.
                let t = s.wall_thickness_mm;
                if s.kind == AuxeticKind::AntiTetrachiral {
                    s.hub_radius_mm = t * (0.5 + (-target / (6. * (1. + target))).sqrt());
                } else {
                    let r = (t / s.strut_length_mm).powi(2);
                    let mut lo = -65_f64;
                    let mut hi = -5_f64;
                    for _ in 0..50 {
                        let mid = (lo + hi) * 0.5;
                        let (sin, cos) = mid.to_radians().sin_cos();
                        let nu = cos * cos * sin * (1. - r)
                            / ((s.height_mm / s.strut_length_mm + sin)
                                * (sin * sin + r * cos * cos));
                        if nu > target { lo = mid } else { hi = mid }
                    }
                    s.angle_deg = (lo + hi) * 0.5;
                }
                let r = generate_auxetic_pad(&s)?;
                if (r.nu_xy - target).abs() > 1e-4 {
                    return Err("target Poisson ratio outside cell range".into());
                }
                (
                    r.mesh,
                    json!({"nu_xy":r.nu_xy,"angle_deg":s.angle_deg,"target_poisson":target,"effective_modulus_mpa":r.effective_modulus_mpa}),
                    format!("Auxetic νxy {:.4}", r.nu_xy),
                )
            } else {
                let r = generate_auxetic_pad(&s)?;
                (
                    r.mesh,
                    json!({"nu_xy":r.nu_xy,"angle_deg":s.angle_deg,"effective_modulus_mpa":r.effective_modulus_mpa}),
                    format!("Auxetic νxy {:.4}", r.nu_xy),
                )
            }
        }
        "phononic" | "phononic_bragg" | "phononic_helmholtz" => {
            let s = PhononicSpec {
                kind: if kind == "phononic_helmholtz" {
                    PhononicKind::Helmholtz
                } else {
                    PhononicKind::Bragg
                },
                target_hz: args.number(
                    "--stopband-hz",
                    d.and_then(|v| v.stopband_hz).unwrap_or(1800.),
                )?,
                ..Default::default()
            };
            let r = generate_phononic_muffler(&s)?;
            (
                r.mesh,
                json!({"target_hz":s.target_hz,"band_gap_hz":r.band_gap_hz,"transmission_loss_db":r.target.transmission_loss_db}),
                format!(
                    "Phononic · {:.1} dB at {} Hz",
                    r.target.transmission_loss_db, s.target_hz
                ),
            )
        }
        "thermal" | "thermal_aniso" => {
            let r = generate_thermal_lattice(&ThermalLatticeSpec::default())?;
            let mut data = json!({"anisotropy_ratio":r.anisotropy_ratio,"conductivity_w_mk":r.conductivity_w_mk});
            if d.and_then(|v| v.anisotropy_ratio)
                .is_some_and(|min| r.anisotropy_ratio < min)
            {
                data["diagnostics"] = json!(["#APPROX! target anisotropy missed"]);
            }
            (
                r.mesh,
                data,
                format!("Thermal anisotropy {:.2}×", r.anisotropy_ratio),
            )
        }
        _ => {
            return Err("expected auxetic, phononic, thermal or a metamaterial declaration".into());
        }
    };
    if !mesh.watertight || mesh.indices.is_empty() {
        return Err("#SOLID! open cell mesh".into());
    }
    if let Some(path) = args.get("--stl") {
        prepare(Path::new(path))?;
        parts_geom::export_stl(&mesh, Path::new(path))?;
    }
    data["kind"] = json!(kind);
    data["watertight"] = json!(true);
    data["triangles"] = json!(mesh.indices.len() / 3);
    data["stl"] = json!(args.get("--stl"));
    Assessment::new((), summary, data).finish()
}

fn clone_scan(args: &V4Args) -> V4Result {
    let spec = CloneRepairSpec {
        part_kind: match args.get("--kind").unwrap_or("auto") {
            "gear" => Some(PartKind::SpurGear),
            "bracket" => Some(PartKind::SymmetricBracket),
            "auto" => None,
            k => return Err(format!("unknown --kind {k}")),
        },
        reinforce: args.get("--reinforce").is_some(),
        ..Default::default()
    };
    let r = match args.file.as_str() {
        "demo-broken-gear" => clone_and_repair_points(&gear_scan(), &spec),
        "demo-broken-bracket" => clone_and_repair_points(&bracket_scan(), &spec),
        path => clone_and_repair_file(Path::new(path), &spec),
    }?;
    let kind = match r.part_kind {
        PartKind::SpurGear => "gear",
        PartKind::SymmetricBracket => "bracket",
    };
    let data = json!({"kind":kind,"thickness_mm":r.thickness_mm,"reinforced":spec.reinforce,"sf_gain_pct":r.reinforcement.sf_gain_pct,
        "gear":r.gear.map(|g|json!({"teeth":g.teeth,"module_mm":g.module_mm,"bore_diameter_mm":g.bore_diameter_mm,"pitch_diameter_mm":g.pitch_diameter_mm})),
        "missing_teeth":r.fracture.sector.map(|s|s.missing_teeth),
        "bracket":r.bracket.map(|b|json!({"span_mm":b.span_mm,"width_mm":b.width_mm,"bores":b.bores.iter().map(|h|json!({"center_mm":h.center_mm,"diameter_mm":h.diameter_mm})).collect::<Vec<_>>()}))});
    emit(
        args,
        r.parts_source,
        data,
        format!("Recovered {kind} · {:.2} mm thick", r.thickness_mm),
    )
}

// Sample the surviving perimeter and bore of a 24-tooth gear with a 60° break.
fn gear_scan() -> Vec<Vec3> {
    let profile = parts_geom::involute_gear_2d(24, 2., 20., 10.);
    let mut pts = vec![];
    for (outer, c) in [(true, &profile.outer), (false, &profile.holes[0])] {
        for (i, &p) in c.points.iter().enumerate() {
            let q = c.points[(i + 1) % c.points.len()];
            for j in 0..6 {
                let v = p.add(q.sub(p).scale(j as f32 / 6.));
                if outer && (37.5..97.5).contains(&v.y.atan2(v.x).to_degrees()) {
                    continue;
                }
                for h in [0., 4., 8.] {
                    pts.push(Vec3::new(v.x, v.y, h));
                }
            }
        }
    }
    pts
}

fn bracket_scan() -> Vec<Vec3> {
    let mut pts = vec![];
    for i in -80..=36 {
        for j in -30..=30 {
            let (x, y) = (i as f32 / 2., j as f32 / 2.);
            if (x >= -18. && y.abs() > 8.) || (x + 30.).hypot(y) < 3. {
                continue;
            }
            for z in [0., 8.] {
                pts.push(Vec3::new(x, y, z));
            }
        }
    }
    for p in Contour2D::circle(Vec2::new(-30., 0.), 3.).points {
        for z in [0., 4., 8.] {
            pts.push(Vec3::new(p.x, p.y, z));
        }
    }
    pts
}
