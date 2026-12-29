#![forbid(unsafe_code)]

//! Proof & simulation CLI commands: `check`, `try`, `optimize`, `solve`.

use super::output::{self, errln, outln};
use super::{
    FEA_PROVENANCE_NOTE, OrientationArg, fea_summary_json, load_model_for_cli,
    load_model_for_cli_at, parse_filament_kind, parse_param_kv, parse_print_orientation,
    resolve_model_disk_path, truncate_str, write_output_file,
};
use crate::multiphysics;
use crate::theme::ThemePreset;
use parts_proof::{ProofOptions, Severity};
use parts_sim::{FeaConfig, FeaResult, FilamentKind, MfgFilter, PrintOrientation, SimInputs};
use parts_view::{HeadlessRenderOpts, RenderMode, ViewPreset};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;

pub(super) fn cmd_check(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut strict = false;
    let mut require_exact = false;
    let mut cal_path: Option<PathBuf> = None;
    let mut json = output::has_json_flag(args);
    let mut overrides = BTreeMap::new();

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--cal=") {
            cal_path = Some(PathBuf::from(val));
            i += 1;
            continue;
        }
        if let Some(val) = arg.strip_prefix("--param=") {
            match parse_param_kv(val) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            }
            i += 1;
            continue;
        }

        match arg {
            "-h" | "--help" => {
                outln!(
                    "usage: parts check <file> [--strict] [--cal <cal.toml>] [--require-exact] [--json] [--param k=v ...]"
                );
                return 0;
            }
            "--strict" => {
                strict = true;
                i += 1;
            }
            "--require-exact" => {
                require_exact = true;
                i += 1;
            }
            "--cal" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --cal requires a path to a calibration TOML file");
                    return 2;
                };
                cal_path = Some(PathBuf::from(v));
                i += 2;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    errln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, v)) => {
                        overrides.insert(k, v);
                    }
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            arg if arg.starts_with('-') => {
                errln!("error: unknown option '{arg}' for check");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    errln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        errln!(
            "usage: parts check <file> [--strict] [--cal <cal.toml>] [--require-exact] [--json] [--param k=v ...]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }
    let cal = match cal_path {
        Some(ref p) => match parts_proof::load_calibration(p) {
            Ok(c) => c,
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        },
        None => parts_proof::default_calibration(),
    };
    let proof_opts = ProofOptions {
        require_exact_brep: require_exact,
        ..ProofOptions::default()
    };
    let report = parts_proof::evaluate_with_options(&doc, &mesh, &effective, &cal, &proof_opts);

    if json {
        match serde_json::to_string_pretty(&report) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize report: {e}");
                return 2;
            }
        }
    } else {
        outln!("{}  [{}]", report.model_name, report.calibration.name);
        outln!(
            "{:<11} {:<6} {:<26} {:<16} {:<18} {:<16} EVIDENCE",
            "CODE",
            "STATE",
            "CHECK",
            "FACE",
            "MEASURED",
            "LIMIT"
        );
        outln!("{}", "-".repeat(104));
        for c in &report.checks {
            let st = match c.severity {
                Severity::Pass => "PASS",
                Severity::Warn => "WARN",
                Severity::Fail => "FAIL",
            };
            outln!(
                "{:<11} {:<6} {:<26} {:<16} {:<18} {:<16} {}",
                c.code.as_str(),
                st,
                truncate_str(&c.title, 26),
                truncate_str(c.face.as_deref().unwrap_or("—"), 16),
                truncate_str(&c.measured, 18),
                truncate_str(&c.limit, 16),
                c.evidence.as_str()
            );
        }
        outln!(
            "\nSummary: {} pass · {} warn · {} fail  (watertight: {}, mass: {:.1} g)",
            report.pass_count,
            report.warn_count,
            report.fail_count,
            report.watertight,
            mesh.total_mass_g
        );
    }

    let failed = report.fail_count > 0 || !report.passed || (strict && report.warn_count > 0);
    if failed { 1 } else { 0 }
}

pub(super) fn cmd_try(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut test_mode: Option<String> = None;
    let mut load_n_opt: Option<f32> = None;
    let mut latch_deg: f32 = 0.0;
    let mut creep_hours: f32 = 0.0;
    let mut material_override: Option<FilamentKind> = None;
    let mut orientation = OrientationArg::Single(PrintOrientation::UprightZ);
    let mut infill: Option<f32> = None;
    let mut walls: Option<u32> = None;
    let mut _fea_flag = false;
    let mut do_toolpath_exact = false;
    let mut do_nonlinear = false;
    let mut do_warp = false;
    let mut do_gradients = false;
    let mut do_thermal = false;
    let mut do_cfd = false;
    let mut heat_w_opt: Option<f64> = None;
    let mut do_magnet = false;
    let mut do_modal = false;
    let mut drop_m: Option<f64> = None;
    let mut montecarlo_n: Option<usize> = None;
    let mut overrides = BTreeMap::new();
    let mut theme = ThemePreset::Graphite;
    let mut width: u32 = 1280;
    let mut height: u32 = 840;
    let mut json = output::has_json_flag(args);
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                outln!(
                    "usage: parts try <file> [--test all] [--load <N>] [--latch <deg>] [--creep-hours <H>] [--material pla|petg|asa|pa12cf] [--orientation upright|flat-x|flat-y|compare] [--infill <0..1>] [--walls <N>] [--fea] [--toolpath-exact] [--nonlinear] [--warp] [--gradients] [--thermal] [--heat-w <W>] [--cfd] [--magnet] [--modal] [--drop <m>] [--montecarlo <N>] [--param k=v ...] [--theme <preset>] [--width <px>] [--height <px>] [--json] [-o <fea.png>]"
                );
                return 0;
            }
            "--test" => match take_val("--test", &mut i) {
                Ok(v) => {
                    let lower = v.to_ascii_lowercase();
                    if !matches!(lower.as_str(), "all" | "xpbd" | "fea") {
                        errln!("error: unknown --test '{v}' (expected all|xpbd|fea)");
                        return 2;
                    }
                    test_mode = Some(lower);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--load" => match take_val("--load", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(n) if n.is_finite() && n > 0.0 => load_n_opt = Some(n),
                    _ => {
                        errln!("error: invalid --load '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--latch" => match take_val("--latch", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(deg) if deg.is_finite() => latch_deg = deg.clamp(0.0, 115.0),
                    _ => {
                        errln!("error: invalid --latch '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--creep-hours" => match take_val("--creep-hours", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(h) if h.is_finite() && h >= 0.0 => creep_hours = h,
                    _ => {
                        errln!("error: invalid --creep-hours '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--material" => {
                match take_val("--material", &mut i).and_then(|v| parse_filament_kind(&v)) {
                    Ok(m) => material_override = Some(m),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--orientation" => {
                match take_val("--orientation", &mut i).and_then(|v| parse_print_orientation(&v)) {
                    Ok(o) => orientation = o,
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--infill" => match take_val("--infill", &mut i) {
                Ok(v) => {
                    let cleaned = v.trim().trim_end_matches('%');
                    match cleaned.parse::<f32>() {
                        Ok(d) if d.is_finite() && d >= 0.0 => {
                            let frac = if v.trim().ends_with('%') || d > 1.0 {
                                d / 100.0
                            } else {
                                d
                            };
                            infill = Some(frac.clamp(0.0, 1.0));
                        }
                        _ => {
                            errln!("error: invalid --infill '{v}'");
                            return 2;
                        }
                    }
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--walls" => match take_val("--walls", &mut i) {
                Ok(v) => match v.parse::<u32>() {
                    Ok(w) if w >= 1 => walls = Some(w),
                    _ => {
                        errln!("error: invalid --walls '{v}' (expected positive integer)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--fea" => {
                _fea_flag = true;
                i += 1;
            }
            "--toolpath-exact" => {
                do_toolpath_exact = true;
                i += 1;
            }
            "--nonlinear" => {
                do_nonlinear = true;
                i += 1;
            }
            "--warp" => {
                do_warp = true;
                i += 1;
            }
            "--gradients" => {
                do_gradients = true;
                i += 1;
            }
            "--thermal" => {
                do_thermal = true;
                i += 1;
            }
            "--heat-w" => match take_val("--heat-w", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(w) if w.is_finite() && w > 0.0 => {
                        heat_w_opt = Some(w.clamp(0.1, 5_000.0));
                        do_thermal = true;
                    }
                    _ => {
                        errln!("error: invalid --heat-w '{v}' (expected positive watts)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--cfd" | "--flow" => {
                do_cfd = true;
                i += 1;
            }
            "--magnet" => {
                do_magnet = true;
                i += 1;
            }
            "--modal" => {
                do_modal = true;
                i += 1;
            }
            "--drop" => match take_val("--drop", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(h) if h.is_finite() && h > 0.0 => drop_m = Some(h.clamp(0.1, 10.0)),
                    _ => {
                        errln!("error: invalid --drop '{v}' (expected positive meters)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--montecarlo" => match take_val("--montecarlo", &mut i) {
                Ok(v) => match v.parse::<usize>() {
                    Ok(n) if n >= 100 => montecarlo_n = Some(n.clamp(100, 100_000)),
                    _ => {
                        errln!("error: invalid --montecarlo '{v}' (expected integer >= 100)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--theme" => match take_val("--theme", &mut i) {
                Ok(v) => {
                    let Some(p) = ThemePreset::from_str_name(&v) else {
                        errln!("error: unknown theme '{v}'");
                        return 2;
                    };
                    theme = p;
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--width" => match take_val("--width", &mut i) {
                Ok(v) => {
                    let Ok(n) = v.parse::<u32>() else {
                        errln!("error: --width requires an integer");
                        return 2;
                    };
                    width = n.clamp(128, 4096);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--height" => match take_val("--height", &mut i) {
                Ok(v) => {
                    let Ok(n) = v.parse::<u32>() else {
                        errln!("error: --height requires an integer");
                        return 2;
                    };
                    height = n.clamp(128, 4096);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for try");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    errln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        errln!(
            "usage: parts try <file> [--test all] [--load <N>] [--latch <deg>] [--creep-hours <H>] [--material pla|petg|asa|pa12cf] [--orientation upright|flat-x|flat-y|compare] [--infill <0..1>] [--walls <N>] [--fea] [--param k=v ...] [--json] [-o <fea.png>]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli_at(&file, &overrides, latch_deg) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let load_n = load_n_opt.unwrap_or_else(|| {
        parts_proof::extract_must_hold_rules(&doc)
            .first()
            .map(|r| r.force_n)
            .unwrap_or(35.0)
    });

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }

    let sim_inputs = SimInputs {
        load_n,
        latch_angle_deg: latch_deg,
        ..SimInputs::default()
    };
    let try_it = parts_sim::run_try_it_suite(&doc, &mesh, &effective, &sim_inputs);

    let material =
        material_override.unwrap_or_else(|| FilamentKind::from_material_str(&doc.material));
    let base_fea_cfg = FeaConfig {
        material,
        orientation: match orientation {
            OrientationArg::Single(o) => o,
            OrientationArg::Compare => PrintOrientation::UprightZ,
        },
        wall_loops: walls.unwrap_or(FeaConfig::default().wall_loops),
        infill_density: infill.unwrap_or(FeaConfig::default().infill_density),
        creep_hours,
        load_n,
        ..FeaConfig::default()
    };

    let (fea, comparisons): (FeaResult, Option<Vec<FeaResult>>) = match orientation {
        OrientationArg::Single(_) => (
            parts_sim::solve_h8_mesh_fea(&doc, &mesh, &base_fea_cfg),
            None,
        ),
        OrientationArg::Compare => {
            let results = parts_sim::compare_orientations_fea(&doc, &mesh, &base_fea_cfg);
            let best = results
                .iter()
                .max_by(|a, b| {
                    let sa = a.safety_factor_xy.min(a.safety_factor_z);
                    let sb = b.safety_factor_xy.min(b.safety_factor_z);
                    sa.total_cmp(&sb)
                })
                .cloned()
                .unwrap_or_else(|| parts_sim::solve_h8_mesh_fea(&doc, &mesh, &base_fea_cfg));
            (best, Some(results))
        }
    };

    let toolpath_exact =
        do_toolpath_exact.then(|| multiphysics::run_toolpath_exact_fea(&doc, &mesh, load_n));
    let nonlinear =
        do_nonlinear.then(|| multiphysics::run_nonlinear_suite(&doc, &mesh, &effective, load_n));
    let warp_rep = do_warp.then(|| multiphysics::run_warpage(&doc, &mesh));
    let gradients_rep = do_gradients.then(|| multiphysics::run_gradients(&doc, &mesh, load_n));
    let synthetic_thermal = (do_thermal || do_cfd) && !multiphysics::doc_has_thermal_source(&doc);
    let thermal_power_override = heat_w_opt.or_else(|| synthetic_thermal.then_some(10.0));
    let thermal_cfd = (do_thermal || do_cfd).then(|| {
        multiphysics::run_thermal_and_cfd_with_power(
            &doc,
            &mesh,
            &effective,
            thermal_power_override,
        )
    });
    let magnet_rep = do_magnet.then(|| multiphysics::run_magnetics(&doc, &effective));
    let modal_rep = do_modal.then(|| multiphysics::run_modal(&doc, &mesh));
    let drop_rep = drop_m.map(|h| multiphysics::run_drop_test(&doc, &mesh, &effective, h));
    let cal_default = parts_proof::default_calibration();
    let montecarlo_rep =
        montecarlo_n.map(|n| multiphysics::run_montecarlo(&doc, &effective, &cal_default, n));

    let mut rendered_info: Option<(String, usize)> = None;
    if let Some(ref png_path) = out_path {
        let (render_mode, scalar_vals) = if do_thermal && let Some(ref tc) = thermal_cfd {
            (
                RenderMode::Thermal,
                tc.cht.thermal_field.vertex_stress_01.clone(),
            )
        } else if do_cfd && let Some(ref tc) = thermal_cfd {
            (
                RenderMode::FlowVelocity,
                tc.cfd.velocity_field.vertex_stress_01.clone(),
            )
        } else if do_modal && let Some(ref mr) = modal_rep {
            (
                RenderMode::ModalMode,
                mr.mode_field.vertex_stress_01.clone(),
            )
        } else if let Some(ref tp) = toolpath_exact {
            (
                RenderMode::FeaStress,
                tp.result.per_vertex_stress.vertex_stress_01.clone(),
            )
        } else {
            (
                RenderMode::FeaStress,
                fea.stress_field.vertex_stress_01.clone(),
            )
        };
        let pal = theme.resolve();
        let (bg, grid, edge, accent) = pal.to_viewport_colors();
        let render_opts = HeadlessRenderOpts {
            width,
            height,
            quad: false,
            preset: ViewPreset::Iso,
            mode: render_mode,
            bg_color: bg,
            grid_color: grid,
            edge_color: edge,
            accent_color: accent,
            stress_values: Some(Arc::new(scalar_vals)),
            ..HeadlessRenderOpts::default()
        };
        let png = match parts_view::render_mesh_png(&mesh, &render_opts) {
            Ok(b) => b,
            Err(e) => {
                errln!("error: Try It heatmap render failed: {e}");
                return 2;
            }
        };
        if let Err(e) = write_output_file(png_path, &png) {
            errln!("error: {e}");
            return 2;
        }
        rendered_info = Some((png_path.display().to_string(), png.len()));
    }

    let xpbd_passed = try_it.passed;
    let fea_passed = match &comparisons {
        Some(list) => list.iter().any(|r| r.passed),
        None => fea.passed,
    };
    let multiphysics_passed = thermal_cfd.as_ref().is_none_or(|t| t.passed)
        && magnet_rep.as_ref().is_none_or(|m| m.passed)
        && modal_rep.as_ref().is_none_or(|m| m.passed)
        && montecarlo_rep.as_ref().is_none_or(|m| m.passed);
    let all_passed = xpbd_passed && fea_passed && multiphysics_passed;

    if json {
        let comp_json = comparisons
            .as_ref()
            .map(|list| list.iter().map(fea_summary_json).collect::<Vec<_>>());
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "passed": all_passed,
            "xpbd_passed": xpbd_passed,
            "fea_passed": fea_passed,
            "multiphysics_passed": multiphysics_passed,
            "provenance": FEA_PROVENANCE_NOTE,
            "config": {
                "load_n": load_n,
                "latch_angle_deg": latch_deg,
                "creep_hours": creep_hours,
                "material": material.as_str(),
                "orientation": match orientation {
                    OrientationArg::Single(o) => o.as_str(),
                    OrientationArg::Compare => "compare",
                },
                "infill_density": base_fea_cfg.infill_density,
                "wall_loops": base_fea_cfg.wall_loops,
            },
            "try_it": try_it,
            "fea": fea_summary_json(&fea),
            "orientation_comparison": comp_json,
            "toolpath_exact": toolpath_exact,
            "nonlinear": nonlinear,
            "warp": warp_rep,
            "gradients": gradients_rep,
            "thermal": thermal_cfd.as_ref().map(|t| serde_json::json!({
                "compute_backend": t.compute_backend,
                "compute_adapter": t.compute_adapter,
                "gpu_thermal_max_c": t.gpu_thermal_max_c,
                "synthetic_test_load": synthetic_thermal,
                "cht": t.cht,
            })),
            "cfd": thermal_cfd.as_ref().map(|t| serde_json::json!({
                "compute_backend": t.compute_backend,
                "gpu_lbm_max_speed_mps": t.gpu_lbm_max_speed_mps,
                "lbm": t.cfd,
            })),
            "magnet": magnet_rep,
            "modal": modal_rep,
            "drop": drop_rep,
            "montecarlo": montecarlo_rep,
            "out": rendered_info.as_ref().map(|(p, _)| p.clone()),
            "bytes": rendered_info.as_ref().map(|(_, b)| *b),
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize try report: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "Try It: {}  ({} · {:.0} N · latch {:.0}° · creep {:.0} h)",
            doc.title,
            material.as_str(),
            load_n,
            latch_deg,
            creep_hours
        );
        outln!("{}", "-".repeat(88));
        outln!(
            "XPBD Mechanism Suite ({} Hz · {} frames): {}",
            try_it.dt_hz,
            try_it.frames_simulated,
            if xpbd_passed { "PASS" } else { "FAIL" }
        );
        for a in &try_it.assertions {
            outln!(
                "  [{:<4}] {:<26} {}  (expected: {})",
                if a.passed { "PASS" } else { "FAIL" },
                a.name,
                a.measured,
                a.expected
            );
        }
        outln!(
            "  Tipping:   crit {:.1}° · margin {:.2} mm · CoM ({:.1}, {:.1}, {:.1}) mm",
            try_it.tipping.critical_tilt_deg,
            try_it.tipping.support_margin_mm,
            try_it.tipping.com_mm.x,
            try_it.tipping.com_mm.y,
            try_it.tipping.com_mm.z
        );
        if let Some(ref snap) = try_it.snap_fit {
            outln!(
                "  Snap-Fit:  insert {:.1} N · hold {:.1} N · strain {:.2}% / {:.2}% ({})",
                snap.peak_insertion_n,
                snap.retention_n,
                snap.max_strain_pct,
                snap.allowable_strain_pct,
                if snap.passes_strain { "PASS" } else { "FAIL" }
            );
        }

        outln!(
            "\nOrthotropic H8 FEA ({} · {}): {}",
            material.as_str(),
            fea.orientation.as_str(),
            if fea.passed { "PASS" } else { "FAIL" }
        );
        outln!(
            "  Mesh/PCG:  {} elements · {} DOFs · {} iters · residual {:.2e}",
            fea.element_count,
            fea.dof_count,
            fea.pcg_iterations,
            fea.residual
        );
        outln!(
            "  Stress:    peak von Mises {:.2} MPa · interlayer Z tension {:.2} MPa · critical {}",
            fea.peak_von_mises_mpa,
            fea.peak_interlayer_tension_mpa,
            fea.critical_face
        );
        outln!(
            "  Safety:    SF_XY {:.2}× · SF_Z {:.2}× · deflection {:.4} mm",
            fea.safety_factor_xy,
            fea.safety_factor_z,
            fea.max_deflection_mm
        );
        outln!("  Provenance: {FEA_PROVENANCE_NOTE}");

        if let Some(ref list) = comparisons {
            outln!("\nOrientation Comparison:");
            outln!(
                "  {:<13} {:>10} {:>10} {:>8} {:>8} {:>9} {:<6}",
                "ORIENTATION",
                "VM (MPa)",
                "Z-TENS",
                "SF_XY",
                "SF_Z",
                "DEFL mm",
                "STATE"
            );
            for r in list {
                outln!(
                    "  {:<13} {:>10.2} {:>10.2} {:>7.2}× {:>7.2}× {:>9.4} {:<6}",
                    r.orientation.as_str(),
                    r.peak_von_mises_mpa,
                    r.peak_interlayer_tension_mpa,
                    r.safety_factor_xy,
                    r.safety_factor_z,
                    r.max_deflection_mm,
                    if r.passed { "PASS" } else { "FAIL" }
                );
            }
        }
        if let Some(ref tp) = toolpath_exact {
            outln!(
                "\nToolpath-Exact Anisotropic H8 FEA ({} layers · {} roads · {} seams): {}",
                tp.sliced_layers,
                tp.exported_roads,
                tp.exported_seams,
                if tp.passed { "PASS" } else { "FAIL" }
            );
            outln!(
                "  Stress:    peak {:.2} MPa · seam {:.2} MPa (SF_seam {:.2}× · SF_XY {:.2}× · SF_Z {:.2}×)",
                tp.result.peak_von_mises_mpa,
                tp.result.peak_seam_stress_mpa,
                tp.result.seam_safety_factor,
                tp.result.xy_safety_factor,
                tp.result.z_safety_factor
            );
        }
        if let Some(ref nl) = nonlinear {
            outln!("\nNonlinear Solid Mechanics & Contact:\n  {}", nl.summary);
        }
        if let Some(ref w) = warp_rep {
            outln!(
                "\nPrint Thermal Warpage ({:?}): max corner lift {:.3} mm ({})",
                w.material,
                w.max_corner_lift_mm,
                if w.warp_passed { "PASS" } else { "WARN/FAIL" }
            );
        }
        if let Some(ref g) = gradients_rep {
            outln!("\nAdjoint Parametric Gradients:\n  {}", g.summary);
            for row in g.gradients.iter().take(5) {
                outln!(
                    "  {:<14} dSF/dp={:+.4}  dMass/dp={:+.3} g  SF/g={:.3}  suggest {:+.2} {}",
                    row.param_name,
                    row.d_sf_dp,
                    row.d_mass_dp,
                    row.sf_per_gram,
                    row.suggested_delta,
                    row.unit
                );
            }
        }
        if let Some(ref tc) = thermal_cfd {
            let synthetic_note = if synthetic_thermal {
                " (synthetic test load — no heat decl in file)"
            } else {
                ""
            };
            outln!(
                "\nThermal & LBM CFD [{} · {}]: {}{}",
                tc.compute_backend,
                tc.compute_adapter,
                if tc.passed { "PASS" } else { "FAIL" },
                synthetic_note
            );
            outln!("  CHT: {}", tc.cht.summary);
            outln!("  CFD: {}", tc.cfd.summary);
        }
        if let Some(ref m) = magnet_rep {
            outln!(
                "\nMagnetostatics ({} on {}): {} (Hall 5 mT trigger @ {:.2} mm)",
                m.spec,
                m.target_face,
                m.pull.summary,
                m.hall_trigger_5mt_mm
            );
        }
        if let Some(ref mo) = modal_rep {
            outln!("\nModal Vibration:\n  {}", mo.summary);
        }
        if let Some(ref dr) = drop_rep {
            outln!("\n14-Orientation Drop Test:\n  {}", dr.summary);
        }
        if let Some(ref mc) = montecarlo_rep {
            outln!("\nMonte Carlo Tolerance Stackup:\n  {}", mc.summary);
        }
        if let Some((path_str, bytes)) = rendered_info {
            outln!("\nRendered heatmap PNG: {path_str} ({width}×{height}, {bytes} bytes)");
        }
    }

    match test_mode.as_deref() {
        Some("all") if !all_passed => 1,
        Some("xpbd") if !xpbd_passed => 1,
        Some("fea") if !fea_passed => 1,
        _ => 0,
    }
}

pub(super) fn cmd_optimize(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut vol_frac: f64 = 0.45;
    let mut mfg_filter = MfgFilter::PrintOverhang {
        max_angle_deg: 45.0,
    };
    let mut overrides = BTreeMap::new();
    let mut json = output::has_json_flag(args);

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                outln!(
                    "usage: parts optimize <file> [--vol-frac 0.45] [--overhang 45|--cnc-3axis|--free] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--vol-frac" => match take_val("--vol-frac", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(vf) if vf.is_finite() && vf > 0.1 && vf <= 0.95 => vol_frac = vf,
                    _ => {
                        errln!("error: invalid --vol-frac '{v}' (expected 0.15..0.90)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--overhang" => match take_val("--overhang", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(deg) if deg.is_finite() && (15.0..=80.0).contains(&deg) => {
                        mfg_filter = MfgFilter::PrintOverhang { max_angle_deg: deg };
                    }
                    _ => {
                        errln!("error: invalid --overhang '{v}' (expected angle in 15..80 deg)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--cnc-3axis" => {
                mfg_filter = MfgFilter::CncThreeAxisTop;
                i += 1;
            }
            "--free" => {
                mfg_filter = MfgFilter::None;
                i += 1;
            }
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for optimize");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    errln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        errln!(
            "usage: parts optimize <file> [--vol-frac 0.45] [--overhang 45|--cnc-3axis|--free] [--param k=v ...] [--json]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let rep = parts_sim::optimize_part_for_doc(&doc, &mesh, vol_frac, mfg_filter);

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "mfg_filter": rep.mfg_filter_name,
            "nx": rep.nx,
            "ny": rep.ny,
            "nz": rep.nz,
            "initial_compliance": rep.initial_compliance,
            "final_compliance": rep.final_compliance,
            "compliance_reduction_pct": rep.compliance_reduction_pct,
            "target_vol_frac": vol_frac,
            "achieved_vol_frac": rep.achieved_vol_frac,
            "overhang_violation_pct": rep.overhang_violation_pct,
            "iterations": rep.iterations,
            "graded_infill_count": rep.graded_infill.len(),
            "recommended_rib_params": rep.recommended_rib_params,
            "passed": rep.passed,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize optimize report: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "SIMP Topology Optimization: {} [{} · {}×{}×{}]",
            doc.title,
            rep.mfg_filter_name,
            rep.nx,
            rep.ny,
            rep.nz
        );
        outln!(
            "  Compliance:    {:.2} -> {:.2} ({:.1}% reduction in {} iters)",
            rep.initial_compliance,
            rep.final_compliance,
            rep.compliance_reduction_pct,
            rep.iterations
        );
        outln!(
            "  Volume Frac:   {:.3} (target {:.3}) · Overhang violations: {:.1}%",
            rep.achieved_vol_frac,
            vol_frac,
            rep.overhang_violation_pct
        );
        outln!("  Graded Infill: {} active cells", rep.graded_infill.len());
        if !rep.recommended_rib_params.is_empty() {
            outln!("  Parametric Rib Recommendations:");
            for hint in &rep.recommended_rib_params {
                outln!("    - {hint}");
            }
        }
        outln!(
            "  Status:        {}",
            if rep.passed { "PASS" } else { "FAIL" }
        );
    }

    if rep.passed { 0 } else { 1 }
}

pub(super) fn cmd_solve(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut objective = parts_sim::SolveObjective::MinimizeMass;
    let mut max_evals: usize = 80;
    let mut write_back = false;
    let mut json = output::has_json_flag(args);

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                outln!(
                    "usage: parts solve <file> [--objective mass|cost|sf|balanced] [--max-evals N] [--write] [--json]"
                );
                return 0;
            }
            "--objective" => match take_val("--objective", &mut i)
                .and_then(|v| multiphysics::parse_solve_objective(&v))
            {
                Ok(o) => objective = o,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--max-evals" => match take_val("--max-evals", &mut i) {
                Ok(v) => match v.parse::<usize>() {
                    Ok(n) if n >= 4 => max_evals = n.clamp(4, 250),
                    _ => {
                        errln!("error: invalid --max-evals '{v}' (expected integer >= 4)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--write" => {
                write_back = true;
                i += 1;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for solve");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    errln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        errln!(
            "usage: parts solve <file> [--objective mass|cost|sf|balanced] [--max-evals N] [--write] [--json]"
        );
        return 2;
    };

    let (doc, _, _) = match load_model_for_cli(&file, &BTreeMap::new()) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let report = match multiphysics::run_parametric_solve(&doc, objective, max_evals) {
        Ok(r) => r,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let mut written_path: Option<String> = None;
    if write_back && report.converged {
        let Some(disk_path) = doc
            .source_path
            .clone()
            .or_else(|| resolve_model_disk_path(&file))
        else {
            errln!("error: --write requires a writable `.parts` file on disk");
            return 2;
        };
        let raw_src = match std::fs::read_to_string(&disk_path) {
            Ok(s) => s,
            Err(e) => {
                errln!("error: failed to read {}: {e}", disk_path.display());
                return 2;
            }
        };
        let updated =
            match multiphysics::apply_solve_params_to_source(&raw_src, &report.best_param_map) {
                Ok(s) => s,
                Err(e) => {
                    errln!("error: failed to update parameters: {e}");
                    return 2;
                }
            };
        if let Err(e) = std::fs::write(&disk_path, updated.as_bytes()) {
            errln!("error: failed to write {}: {e}", disk_path.display());
            return 2;
        }
        written_path = Some(disk_path.display().to_string());
    }

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "objective": multiphysics::solve_objective_label(objective),
            "written": written_path,
            "converged": report.converged,
            "mass_delta_pct": report.mass_delta_pct,
            "sf_delta_pct": report.sf_delta_pct,
            "constraints_fixed": report.constraints_fixed,
            "evaluations_used": report.evaluations_used,
            "best_param_map": report.best_param_map,
            "initial": report.initial,
            "best": report.best,
            "pareto_frontier": report.pareto_frontier,
            "summary": report.summary,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize solve report: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "Autonomous Solve: {} [objective: {}, evals: {}]",
            doc.title,
            multiphysics::solve_objective_label(objective),
            report.evaluations_used
        );
        outln!(
            "  Initial -> Best: mass {:.2} g -> {:.2} g ({:+.1}%) · SF {:.2}× -> {:.2}× ({:+.1}%) · {} constraint(s) fixed",
            report.initial.mass_g,
            report.best.mass_g,
            report.mass_delta_pct,
            report.initial.min_sf,
            report.best.min_sf,
            report.sf_delta_pct,
            report.constraints_fixed
        );
        outln!("  Winning parameters:");
        for (k, v) in &report.best_param_map {
            outln!("    {k} = {v:.4}");
        }
        outln!(
            "\nPareto Frontier:\n{}",
            parts_sim::format_pareto_ascii(&report)
        );
        if let Some(ref wp) = written_path {
            outln!("Wrote winning parameters to {wp}");
        }
    }

    if report.converged { 0 } else { 1 }
}
