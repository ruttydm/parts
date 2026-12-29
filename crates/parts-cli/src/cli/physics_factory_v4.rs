#![forbid(unsafe_code)]
//! Reduced-order physics, production economics and offline hardware review.
use super::{
    V4Args, V4Output, V4Result, declarations, load_git_head_model, load_model_for_cli,
    resolve_model_disk_path, write_output_file,
};
use parts_geom::{SceneMesh, Vec3};
use parts_lang::{PartDoc, SidecarView, V4MustRule, factory::*};
use parts_view::{ClearanceCone, physics_v2::*, pr_pack::*};
use serde_json::json;
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write,
    path::Path,
};

fn top(mesh: &SceneMesh) -> Vec3 {
    let c = mesh.bounds.center();
    Vec3::new(c.x, c.y, mesh.bounds.max.z + 1.)
}

pub(super) fn aero(args: &V4Args, mesh: &SceneMesh) -> V4Result {
    let blade = PropellerBladeSpec {
        rpm: args.number("--rpm", 8000.)? as f32,
        ..Default::default()
    };
    let fluid = AeroFluidSpec {
        cruise_mps: args.number("--cruise-ms", 12.)? as f32,
        ..Default::default()
    };
    let r = analyze_fsi_aero(mesh, &fluid, &blade)?;
    let sound = analyze_acoustics_fdtd(
        mesh,
        &AcousticSourceSpec {
            origin: top(mesh),
            rpm: blade.rpm,
            blade_count: blade.blade_count,
            ..Default::default()
        },
    )?;
    let data = json!({"rpm":blade.rpm,"cruise_mps":fluid.cruise_mps,"cl":r.cl,"cd":r.cd,
        "thrust_n":r.thrust_n,"shaft_torque_nm":r.shaft_torque_nm,"hover_efficiency_g_per_w":r.hover_efficiency_g_per_w,
        "tip_deflection_mm":r.tip_deflection_mm,"flutter_margin":r.flutter_margin,"flutter_speed_mps":r.flutter_speed_mps,
        "peak_spl_dba_1m":sound.peak_spl_dba_1m,"blade_pass_hz":sound.blade_pass_hz,"dominant_hz":sound.dominant_hz,
        "assumptions":{"radius_mm":blade.radius_mm,"blades":blade.blade_count,"chord_mm":blade.chord_mm,"reference_pa_1m":0.1},
        "diagnostic":r.diagnostic});
    let text = format!(
        "Cl {:.4}   Cd {:.4}   thrust {:.3} N   torque {:.4} Nm   {:.2} g/W\nTip {:.3} mm   flutter margin {:.2}   {:.1} dBA at 1 m   {}",
        r.cl,
        r.cd,
        r.thrust_n,
        r.shaft_torque_nm,
        r.hover_efficiency_g_per_w,
        r.tip_deflection_mm,
        r.flutter_margin,
        sound.peak_spl_dba_1m,
        r.diagnostic.unwrap_or("")
    );
    Ok(V4Output::new(data, text, r.diagnostic.is_some()))
}

fn vector(a: [f64; 3]) -> Vec3 {
    Vec3::from_array(a.map(|x| x as f32))
}

pub(crate) struct Sensor {
    name: String,
    pub cone: ClearanceCone,
    pub report: OpticsReport,
}
pub(crate) fn sensors(
    args: &V4Args,
    doc: &PartDoc,
    mesh: &SceneMesh,
) -> Result<Vec<Sensor>, String> {
    let d = declarations(doc)?;
    let mut results = vec![];
    for i in 0..d.optics.len().max(1) {
        let s = d.optics.get(i);
        let name = s.map_or("camera", |s| &s.name);
        let origin = s
            .and_then(|s| s.origin_mm)
            .map_or_else(|| top(mesh), vector);
        let axis = s.and_then(|s| s.dir).map_or(Vec3::Z, vector);
        let fov_deg = args.number(
            "--fov",
            s.and_then(|s| s.fov_h_deg.or(s.fov_v_deg)).unwrap_or(90.),
        )? as f32;
        let samples = 512;
        let spec = match s.and_then(|s| s.kind.as_deref()).unwrap_or("camera_fov") {
            "camera" | "camera_fov" => OpticalSensorSpec::CameraFov {
                origin,
                axis,
                fov_deg,
                samples,
            },
            "lidar" | "lidar_cone" => OpticalSensorSpec::LidarCone {
                origin,
                axis,
                fov_deg,
                samples,
            },
            "led" | "light_pipe" | "led_light_pipe" => {
                let mut pipes = mesh.parts.iter().filter_map(|p| {
                    let material = match p.material.to_ascii_lowercase().as_str() {
                        "pmma" | "acrylic" | "pmma acrylic" => OpticalMaterial::PmmaAcrylic,
                        "pc" | "polycarbonate" => OpticalMaterial::Polycarbonate,
                        "bk7" | "glass" | "glassbk7" | "n-bk7" => OpticalMaterial::GlassBk7,
                        _ => return None,
                    };
                    Some((p, material))
                });
                let (p, material) = pipes
                    .clone()
                    .find(|(p, _)| p.name == name)
                    .or_else(|| {
                        let first = pipes.next()?;
                        pipes.next().is_none().then_some(first)
                    })
                    .ok_or("#REF! expected one dielectric pipe or a part matching the LED name")?;
                OpticalSensorSpec::LedLightPipe {
                    origin,
                    axis,
                    fov_deg,
                    samples,
                    pipe_part_id: p.part_id,
                    material,
                    exit_face: None,
                }
            }
            k => return Err(format!("unknown optical sensor {k}")),
        };
        let report = analyze_optics(mesh, &spec)?;
        results.push(Sensor {
            name: name.into(),
            report,
            cone: ClearanceCone {
                origin,
                axis: axis.normalize(),
                fov_deg,
                radius_mm: mesh.bounds.radius(),
            },
        });
    }
    Ok(results)
}

pub(super) fn optics(args: &V4Args, doc: &PartDoc, mesh: &SceneMesh) -> V4Result {
    let mut rows = vec![];
    let mut text = String::new();
    let mut failed = false;
    for s in sensors(args, doc, mesh)? {
        let r = s.report;
        failed |= r.diagnostic.is_some();
        let _ = writeln!(
            text,
            "{}   {:.2}% occluded   {:.2}% transmission   {} TIR   {}",
            s.name,
            r.occluded_percent,
            r.transmission_percent,
            r.tir_count,
            r.diagnostic.unwrap_or("")
        );
        rows.push(json!({"name":s.name,"origin_mm":s.cone.origin,"fov_deg":s.cone.fov_deg,"occluded_percent":r.occluded_percent,
            "offending_faces":r.offending_faces,"transmission_percent":r.transmission_percent,"tir_count":r.tir_count,"diagnostic":r.diagnostic}));
    }
    let mut data = rows[0].clone();
    data["sensors"] = rows.into();
    Ok(V4Output::new(data, text, failed))
}

pub(crate) fn antennas(
    args: &V4Args,
    doc: &PartDoc,
    mesh: &SceneMesh,
) -> Result<Vec<(String, RfAntennaSpec, RfKeepoutReport)>, String> {
    let d = declarations(doc)?;
    let mut results = vec![];
    // Importer labels describe packages, whereas the RF screen distinguishes
    // conductive from dielectric envelopes. Preserve unknown-material errors.
    let mut scene = std::borrow::Cow::Borrowed(mesh);
    for (i, p) in mesh.parts.iter().enumerate() {
        let material = match p.material.as_str() {
            "Epoxy Mold Compound" => "epoxy resin",
            "PBT Polymer" => "PBT plastic",
            "Silicone Lens" => "silicone resin",
            "LCP/Stainless" => "stainless steel",
            "NdFeB N52 (NiCuNi)" => "nickel plated metal",
            // Conservative conductive envelope for the inductor winding and SMD terminations.
            "Ferrite Core" | "Ceramic SMD" => "metal terminals",
            s if s.starts_with("Silicone AWG") => "copper wire",
            _ => continue,
        };
        scene.to_mut().parts[i].material = material.into();
    }
    for i in 0..d.rf.len().max(1) {
        let a = d.rf.get(i);
        let spec = RfAntennaSpec {
            feed: a
                .and_then(|s| s.origin_mm)
                .map_or_else(|| top(mesh), vector),
            frequency_ghz: args.number("--freq-ghz", a.and_then(|s| s.freq_ghz).unwrap_or(2.4))?
                as f32,
            samples: 512,
            ..Default::default()
        };
        let r = analyze_rf_keepout(&scene, &spec)?;
        results.push((a.map_or("antenna", |s| &s.name).into(), spec, r));
    }
    Ok(results)
}

pub(super) fn rf(args: &V4Args, doc: &PartDoc, mesh: &SceneMesh) -> V4Result {
    let mut rows = vec![];
    let mut text = String::new();
    let mut failed = false;
    for (name, s, r) in antennas(args, doc, mesh)? {
        failed |= r.diagnostic.is_some();
        let _ = writeln!(
            text,
            "{name}   {:.2} GHz   {:.2}% sky view   {:.2} dB attenuation   VSWR {:.2}   {}",
            s.frequency_ghz,
            r.sky_view_percent,
            r.gain_attenuation_db,
            r.vswr,
            r.diagnostic.unwrap_or("")
        );
        rows.push(json!({"name":name,"feed_mm":s.feed,"assumptions":"Importer packages use dielectric bodies, conductive envelopes for windings, leads and wire","frequency_ghz":s.frequency_ghz,"sky_view_percent":r.sky_view_percent,
            "gain_attenuation_db":r.gain_attenuation_db,"vswr":r.vswr,"offending_faces":r.offending_faces,
            "reactive_radius_mm":r.reactive_radius_mm,"fresnel_radius_mm":r.fresnel_radius_mm,"diagnostic":r.diagnostic}));
    }
    let mut data = rows[0].clone();
    data["antennas"] = rows.into();
    Ok(V4Output::new(data, text, failed))
}

pub(super) fn factory(args: &V4Args, doc: &PartDoc, mesh: &SceneMesh) -> V4Result {
    let d = declarations(doc)?;
    let mut config = if let Some(path) = args.get("--config") {
        parse_factory_toml(&std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?)?
    } else {
        let mut config = FactoryConfig::default();
        if let Some(f) = d.factory {
            if let Some(s) = f.provider {
                config.provider = s
            }
            if let Some(s) = f.region {
                config.region = s
            }
            if let Some(q) = f.quantities {
                config.quantities = q
            }
        }
        config
    };
    if let Some(qty) = args.get("--qty") {
        config.quantities = qty
            .split(',')
            .map(|s| {
                s.trim()
                    .parse::<u32>()
                    .map_err(|_| format!("invalid quantity {s}"))
            })
            .collect::<Result<_, _>>()?;
    }
    config.validate()?;
    let mut r = compile_factory_economics(doc, mesh, &[], Some(&config));
    let mut failed = r.batch_curve.is_empty();
    for rule in d.must_rules {
        if let V4MustRule::UnitCost { max_eur, qty } = rule {
            let check = compile_factory_economics(doc, mesh, &[qty], Some(&config));
            if check
                .batch_curve
                .first()
                .is_none_or(|b| b.unit_cost_eur > max_eur)
                || !check.diagnostics.is_empty()
            {
                failed = true;
                r.diagnostics
                    .push(format!("Cannot verify unit cost <= {max_eur} EUR at {qty}"));
            }
        }
    }
    if args.get("--manifest").is_some() {
        args.write("--manifest", &export_factory_manifest_toml(&config)?)?;
    }
    if args.get("--manual").is_some() {
        args.write(
            "--manual",
            &generate_interactive_assembly_manual_html(doc, mesh),
        )?;
    }
    let mut text = String::from("Quantity   EUR/unit   EUR/batch   Lead days\n");
    for b in &r.batch_curve {
        let _ = writeln!(
            text,
            "{:8} {:10.2} {:11.2} {:11}",
            b.qty, b.unit_cost_eur, b.batch_cost_eur, b.lead_time_days
        );
    }
    for c in &r.break_even_crossings {
        let _ = writeln!(
            text,
            "Break-even  {}  {:?} → {:?} at {}",
            c.part, c.from, c.to, c.qty
        );
    }
    for l in &r.top_levers {
        let _ = writeln!(
            text,
            "{}   {}   save {:.2} EUR/unit",
            l.part, l.action, l.savings_eur_per_unit
        );
    }
    text.push_str(&r.diagnostics.join("\n"));
    Ok(V4Output::new(json!(r), text, failed))
}

fn checks(doc: &PartDoc, mesh: &SceneMesh) -> BTreeMap<String, bool> {
    let proof = parts_proof::evaluate(
        doc,
        mesh,
        &doc.current_params(),
        &parts_proof::default_calibration(),
    );
    let mut out = BTreeMap::new();
    for c in proof.checks {
        let key = format!(
            "{} {} {}",
            c.code.as_str(),
            c.title,
            c.face.as_deref().unwrap_or("")
        );
        *out.entry(key).or_insert(true) &= c.severity == parts_proof::Severity::Pass;
    }
    out
}

fn unit_cost(doc: &PartDoc, mesh: &SceneMesh) -> Result<f32, String> {
    let report = compile_factory_economics(doc, mesh, &[1], None);
    report
        .batch_curve
        .first()
        .map(|b| b.unit_cost_eur as f32)
        .ok_or_else(|| report.diagnostics.join(", "))
}

pub(super) fn pr_pack(
    args: &V4Args,
    doc: &PartDoc,
    mesh: SceneMesh,
    view: SidecarView,
) -> V4Result {
    let base = args.get("--base").unwrap_or("HEAD");
    let (base_ref, before, base_mesh) = if base == "HEAD" {
        let path = resolve_model_disk_path(&args.file).ok_or("HEAD requires a tracked design")?;
        let (label, doc, mesh) = load_git_head_model(&path)?;
        (label, doc.ok_or("HEAD requires a .parts design")?, mesh)
    } else {
        let (d, m, _) = load_model_for_cli(base, &BTreeMap::new())?;
        (base.to_owned(), d, m)
    };
    let params = |doc: &PartDoc| {
        doc.params
            .iter()
            .map(|p| (p.name.clone(), format!("{} {}", p.value, p.unit)))
            .collect::<BTreeMap<_, _>>()
    };
    let a = params(&before);
    let b = params(doc);
    let param_deltas = a
        .keys()
        .chain(b.keys())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .filter(|k| a.get(*k) != b.get(*k))
        .map(|k| PrParamDelta {
            name: k.clone(),
            before: a.get(k).cloned().unwrap_or_default(),
            after: b.get(k).cloned().unwrap_or_default(),
        })
        .collect();
    let old = checks(&before, &base_mesh);
    let new = checks(doc, &mesh);
    let check_deltas = old
        .iter()
        .filter_map(|(name, &before_pass)| {
            Some(PrCheckDelta {
                name: name.clone(),
                before_pass,
                after_pass: *new.get(name)?,
            })
        })
        .collect();
    let input = PrPackInput {
        title: doc.title.clone(),
        base_ref,
        head_ref: args.file.clone(),
        diff: parts_geom::compute_spatial_diff(&mesh, &base_mesh),
        mass_before_g: base_mesh.total_mass_g,
        mass_after_g: mesh.total_mass_g,
        cost_before_eur: unit_cost(&before, &base_mesh)?,
        cost_after_eur: unit_cost(doc, &mesh)?,
        base_mesh,
        head_mesh: mesh,
        check_deltas,
        param_deltas,
        existing_pins: view
            .pins
            .into_iter()
            .filter(|p| !p.resolved)
            .map(|p| (p.face, p.text))
            .collect(),
    };
    let (html, r) = generate_spatial_pr_html(&input);
    let path = args.get("--out").unwrap_or("pr-review.html");
    write_output_file(Path::new(path), html.as_bytes())?;
    let data = json!({"out":path,"base":input.base_ref,"html_bytes":r.html_bytes,"base_triangles":r.base_triangles,
        "head_triangles":r.head_triangles,"mass_delta_g":r.mass_delta_g,"cost_delta_eur":r.cost_delta_eur,"iou_percent":r.iou_percent,
        "regressions":r.regressions,"fixes":r.fixes,"pin_count":r.pin_count,"param_deltas":input.param_deltas.len(),"checks":input.check_deltas.len()});
    Ok(V4Output::new(
        data,
        format!(
            "{path}   IoU {:.2}%   {} regressions   {} fixes",
            r.iou_percent, r.regressions, r.fixes
        ),
        false,
    ))
}
