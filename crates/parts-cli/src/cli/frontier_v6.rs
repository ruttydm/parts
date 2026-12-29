#![forbid(unsafe_code)]

//! Frontier scenarios share typed inputs and diagnostics across all entry points.
mod inputs;
use super::{V4Args, V4Output, V4Result, write_output_file};
pub(crate) use inputs::Inputs;
use parts_geom::{SceneMesh, SurfaceKind};
use parts_lang::PartDoc;
use parts_sim::{battery, compressible, durability, em_fdtd, iga, mpm_sph, multiphase, surrogate};
use serde_json::json;
use std::path::Path;

pub(super) fn run(verb: &str, args: &V4Args, doc: &PartDoc, mesh: &SceneMesh) -> V4Result {
    let input = Inputs::new(doc, args)?;
    let (mut data, summary, failed) = match verb {
        "em" => {
            let spec = input.em(doc, mesh)?;
            let r = input.analyze_em(doc, mesh, &spec);
            let mut data = json!({"spec":spec,"grid_cells":r.grid_cells,"cell_mm":r.cell_mm,"dt_s":r.dt_s,
                "feed_edge":r.feed_edge,"sweep":r.sweep,"radiation":r.radiation.as_ref().map(|p|json!({
                "frequency_hz":p.frequency_hz,"peak_3m_dbuv_m":p.peak_3m_dbuv_m,"peak_gain_dbi":p.peak_gain_dbi,
                "radiated_w":p.radiated_w,"radiation_efficiency":p.radiation_efficiency})),
                "diagnostics":r.diagnostics});
            let mut summary = format!("EMI at {:.4} GHz", spec.frequency_hz / 1e9);
            if let Some(p) = r.radiation {
                summary.push_str(&format!(", {:.2} dBµV/m at 3 m", p.peak_3m_dbuv_m));
            }
            if args.get("--qi").is_some() {
                let a = em_fdtd::Coil {
                    inner_radius_m: 0.012,
                    turns: 4,
                    pitch_m: 0.001,
                    wire_radius_m: 0.0003,
                    resistance_ohm: 0.12,
                };
                let b = em_fdtd::Coil { turns: 3, ..a };
                let q = em_fdtd::QiSpec {
                    gap_m: 0.005,
                    offset_m: [0.002, -0.001],
                    frequency_hz: 150e3,
                    load_ohm: 4.,
                    shield_factor: 1.,
                    panels_per_turn: 160,
                };
                let report = em_fdtd::qi_coupling(a, b, q)?;
                summary.push_str(&format!(", reference Qi coupling {:.3}", report.coupling));
                data["qi"] = json!(report);
                data["qi_reference"] = json!({"primary":a,"secondary":b,"spec":q});
            }
            (
                data,
                summary,
                r.sweep.is_none() || !r.diagnostics.is_empty(),
            )
        }
        "mpm" => {
            let (s, drop_m) = input.mpm()?;
            let mut r = mpm_sph::simulate_mpm_impact(doc, mesh, &s);
            let mut summary = format!(
                "Impact damage {:.1}%, {} fractured particles",
                100. * r.peak_damage,
                r.fractured_particles
            );
            let slosh = if args.get("--slosh").is_some() {
                let tank = mpm_sph::SphSloshSpec::default();
                let fluid = mpm_sph::simulate_sph_slosh(&tank);
                r.diagnostics.extend(fluid.diagnostics);
                summary.push_str(&format!(
                    ", reference tank impulse {:.3} N·s",
                    fluid.wall_impulse_ns
                ));
                Some(
                    json!({"tank_m":tank.tank_m,"initial_mass_kg":fluid.initial_mass_kg,"final_mass_kg":fluid.final_mass_kg,
                    "wall_impulse_ns":fluid.wall_impulse_ns,"tank_force_n":fluid.tank_force_n,"elapsed_s":fluid.elapsed_s}),
                )
            } else {
                None
            };
            (
                json!({"peak_damage":r.peak_damage,"fractured_particles":r.fractured_particles,"fractured_fraction":r.fractured_fraction,
                "particles":r.particles.len(),"steps":r.steps,"elapsed_s":r.elapsed_s,"initial_velocity_m_s":s.initial_velocity_m_s,
                "drop_m":drop_m,"material":input.decl.mpm.and_then(|m|m.material),
                "slosh":slosh,"diagnostics":r.diagnostics}),
                summary,
                r.particles.is_empty() || !r.diagnostics.is_empty(),
            )
        }
        "multiphase" => {
            let spec = input.multiphase()?;
            let r = multiphase::analyze_multiphase_and_seal(doc, mesh, &spec);
            let mut summary = format!("Cold plate {:.1} W", spec.plate.heat_w);
            if let Some(plate) = r.plate {
                summary.push_str(&format!(", peak wall {:.2} K", plate.max_wall_k))
            }
            if let Some(seal) = &r.seal {
                summary.push_str(&format!(
                    ", minimum squeeze {:.1}%",
                    seal.min_squeeze * 100.
                ))
            }
            (
                json!({"spec":spec,"seal":r.seal,"plate":r.plate,"diagnostics":r.diagnostics}),
                summary,
                r.plate.is_none() || r.seal.is_none() || !r.diagnostics.is_empty(),
            )
        }
        "battery" => {
            let spec = input.battery()?;
            let mut r = battery::analyze_battery_pack(doc, mesh, &spec);
            let mut summary = format!("{:?}, {} cycles", spec.cell, spec.swelling.cycles);
            if let Some(d) = &mut r.discharge {
                summary.push_str(&format!(", {:.2} Wh per cell", d.delivered_wh));
                d.samples.clear();
            }
            if let Some(p) = &r.propagation {
                summary.push_str(&format!(
                    ", contained for {:.0} s: {}",
                    p.window_s, p.contained
                ));
            }
            let mut data = json!({"spec":spec,"discharge":r.discharge,"propagation":r.propagation,"swelling":r.swelling,
                "minimum_firewall_mm":r.minimum_firewall_mm,"diagnostics":r.diagnostics});
            if let Some(obj) = data["discharge"].as_object_mut() {
                obj.remove("samples");
            }
            (
                data,
                summary,
                r.discharge.is_none()
                    || r.propagation.is_none()
                    || r.swelling.is_none()
                    || !r.diagnostics.is_empty(),
            )
        }
        "iga" => {
            let d = input.decl.iga;
            let load = match args.get("--load-n") {
                Some(v) => v.parse::<f64>().map_err(|_| "invalid --load-n")?,
                None => d.as_ref().and_then(|v| v.load_n).unwrap_or(100.),
            };
            let size = mesh.bounds.size();
            let area = f64::from(size.y) * f64::from(size.z);
            if !load.is_finite() || load == 0. || !area.is_finite() || area <= 0. {
                return Err("expected finite nonzero load and positive YZ area".into());
            }
            let mut spec = iga::IgaSpec {
                nominal_stress_mpa: load / area,
                ..Default::default()
            };
            if let Some(feature) = d.and_then(|v| v.feature) {
                spec.face_path = mesh
                    .faces
                    .iter()
                    .find(|f| {
                        !f.is_bought
                            && match f.kind {
                                SurfaceKind::Torus { .. } => feature == "fillet",
                                SurfaceKind::Cylinder { .. } => {
                                    f.path.to_lowercase().contains("fillet")
                                        == (feature == "fillet")
                                }
                                _ => false,
                            }
                    })
                    .map(|f| f.path.clone())
                    .or(Some(feature));
            }
            let r = iga::analyze_nurbs_iga(doc, mesh, &spec);
            (
                json!({"spec":spec,"load_n":load,"gross_yz_mm2":area,"face_path":r.face_path,"kt_factor":r.kt_factor,
                "peak_von_mises_mpa":r.peak_von_mises_mpa,"diagnostics":[r.diagnostic]}),
                format!(
                    "Local IGA Kt {:.3}, peak von Mises {:.3} MPa",
                    r.kt_factor, r.peak_von_mises_mpa
                ),
                r.face_path.is_none() || r.vertex_stress_01.is_empty(),
            )
        }
        "compressible" => {
            let spec = input.flow(doc)?;
            let mut r = compressible::analyze_compressible_flow(doc, mesh, &spec);
            // Projection onto the CAD mesh is always approximate, even
            // when the prescribed flow problem converged without a fault.
            let failed = r.vertex_mach_01.is_empty()
                || r.diagnostics
                    .iter()
                    .any(|d| !d.starts_with("#APPROX! prescribed flow domain"));
            let summary = format!(
                "Peak Mach {:.3}, exit Mach {:.3}, mass flow {:.4} kg/s",
                r.peak_mach, r.exit_mach, r.mass_flow_kg_s
            );
            r.vertex_mach_01.clear();
            r.vertex_pressure_01.clear();
            let mut data = json!(r);
            if let Some(obj) = data.as_object_mut() {
                obj.remove("vertex_mach_01");
                obj.remove("vertex_pressure_01");
                if matches!(spec, compressible::CompressibleSpec::Planar(_)) {
                    for k in ["thrust_n", "isp_s", "throat_mach"] {
                        obj.remove(k);
                    }
                }
            }
            data["spec"] = json!(spec);
            (data, summary, failed)
        }
        "durability" => {
            let (spec, years) = input.durability(doc)?;
            let mut r = durability::analyze_durability_10yr(doc, mesh, &spec);
            if let Some(f) = &mut r.fatigue {
                f.curve.clear();
            }
            let mut data = json!({"spec":spec,"years":years,"moisture_years":10,"fatigue":r.fatigue,"moisture":r.moisture,
                "laminate":r.laminate,"diagnostics":r.diagnostics});
            if let Some(obj) = data["fatigue"].as_object_mut() {
                obj.remove("curve");
            }
            (
                data,
                format!(
                    "Fatigue duty {:.0} cycles over {years:.2} years, ten-year moisture at {:.1}% RH",
                    spec.paris.target_cycles, spec.moisture.rh_percent
                ),
                r.fatigue.is_none() || r.moisture.is_none() || !r.diagnostics.is_empty(),
            )
        }
        "train-surrogate" => return train(args, doc, &input),
        _ => return Err(format!("unknown command {verb}")),
    };
    data["passed"] = json!(!failed);
    let mut text = summary;
    for diagnostic in data["diagnostics"].as_array().into_iter().flatten() {
        text.push('\n');
        if let Some(msg) = diagnostic.as_str() {
            text.push_str(msg)
        } else {
            text.push_str(&format!(
                "{} {}",
                diagnostic["code"].as_str().unwrap_or(""),
                diagnostic["message"].as_str().unwrap_or("")
            ))
        }
    }
    Ok(V4Output::new(data, text, failed))
}

fn train(args: &V4Args, doc: &PartDoc, input: &Inputs<'_>) -> V4Result {
    let spec = input.training()?;
    let out = args
        .get("--out")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| Path::new(&args.file).with_extension("surrogate.bin"));
    if let Some(src) = &doc.source_path
        && out
            .canonicalize()
            .is_ok_and(|p| Some(p) == src.canonicalize().ok())
    {
        return Err("surrogate output would overwrite the design".into());
    }
    let trained = surrogate::distill_surrogate_for_doc(doc, &spec)?;
    let bytes = trained.to_bytes();
    let params = doc.current_params();
    let mut timings: [u64; 31] =
        std::array::from_fn(|_| trained.predict_fast(&params, &[]).latency_us);
    timings.sort_unstable();
    let median = timings[timings.len() / 2];
    let l2 = &trained.validation;
    let g = l2.globals;
    let validation = json!({"safety_factor_xy":g.safety_factor_xy,"safety_factor_z":g.safety_factor_z,
        "max_deflection_mm":g.max_deflection_mm,"mass_g":g.mass_g,"peak_temp_c":g.peak_temp_c,
        "field":l2.field,"designs":l2.designs,"field_designs":l2.field_designs});
    write_output_file(&out, &bytes)?;
    Ok(V4Output::new(
        json!({"out":out,"bytes":bytes.len(),"samples":spec.train_samples,
        "validation_l2":validation,"median_latency_us":median,"diagnostics":[],"passed":true,
        "max_ood_radius":input.decl.surrogate.as_ref().and_then(|d|d.max_ood_radius)}),
        format!(
            "{} · validation L2 {validation} · median latency {median} µs",
            out.display()
        ),
        false,
    ))
}
