#![forbid(unsafe_code)]

//! 3D print slicing, assembly guides, BOM, printer dispatch, release bundles, and packs:
//! `slice`, `bom`, `dispatch`, `bundle`, `packs`, `guide`.

use super::output::{self, errln, out, outln};
use super::{
    apply_cal_to_slice_options, flavor_label, infill_label, load_model_for_cli,
    parse_infill_pattern, parse_param_kv, parse_printer_flavor, parse_seam_style,
    parse_support_style, seam_style_label, support_style_label, truncate_str, write_output_file,
};
use crate::multiphysics;
use parts_fab::{
    InfillPattern, MouseEarDisk, OrientationRecommendation, PrinterFlavor, PrinterTarget,
    PurgeReport, SeamStyle, SliceOptions, SupportStyle, WarpCompensationReport,
};
use parts_geom::SceneMesh;
use parts_sim::{FeaConfig, FilamentKind};
use serde::Serialize;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

#[derive(Serialize)]
struct SliceCliJson<'a> {
    file: &'a str,
    title: &'a str,
    out: Option<String>,
    infill_pattern: &'static str,
    infill_density: f32,
    wall_loops: usize,
    layer_height_mm: f32,
    supports: bool,
    support_style: &'static str,
    seam_style: &'static str,
    scarf_length_mm: f32,
    reinforce_fea: bool,
    stress_zone_count: usize,
    printer_flavor: &'static str,
    total_layers: usize,
    plate_count: usize,
    plates: &'a [parts_fab::PlateLayout],
    total_arcs: usize,
    g2_g3_arcs: usize,
    max_arc_error_mm: f32,
    peak_flow_mm3_s: f32,
    total_mass_g: f32,
    est_print_time_sec: f32,
    total_reinforced_moves: usize,
    scarf_seams: usize,
    tree_branch_count: usize,
    purge: &'a PurgeReport,
    auto_orient: Option<&'a OrientationRecommendation>,
    pre_warp_applied: bool,
    warp_max_corner_lift_mm: Option<f32>,
    prewarp_comp: Option<&'a WarpCompensationReport>,
    mouse_ear_count: usize,
    mouse_ears: &'a [MouseEarDisk],
    gcode_bytes: usize,
    passed: bool,
    oracle: &'a parts_fab::GcodeOracleReport,
}

pub(super) fn cmd_slice(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut infill: Option<InfillPattern> = None;
    let mut density: Option<f32> = None;
    let mut walls: Option<usize> = None;
    let mut layer: Option<f32> = None;
    let mut supports: Option<bool> = None;
    let mut support_style: Option<SupportStyle> = None;
    let mut seam_style: Option<SeamStyle> = None;
    let mut scarf_len: Option<f32> = None;
    let mut reinforce_fea = false;
    let mut auto_orient = false;
    let mut pre_warp = false;
    let mut mouse_ears = false;
    let mut multi_material: Option<usize> = None;
    let mut seam_away: Vec<String> = Vec::new();
    let mut printer_flavor: Option<PrinterFlavor> = None;
    let mut cal_path: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();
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
                    "usage: parts slice <file> [--infill gyroid|grid] [--density 0.20] [--walls 3] [--layer 0.20] [--supports|--no-supports] [--support-style grid|tree] [--seam-style aligned|scarf] [--scarf-len 8.0] [--seam-away <face>...] [--reinforce-fea] [--auto-orient] [--multi-material <N>] [--printer bambu|klipper] [--cal <cal.toml>] [--param k=v ...] [--json] [-o <out.gcode>]"
                );
                return 0;
            }
            "--infill" => match take_val("--infill", &mut i).and_then(|v| parse_infill_pattern(&v))
            {
                Ok(p) => infill = Some(p),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--density" => match take_val("--density", &mut i) {
                Ok(v) => {
                    let cleaned = v.trim().trim_end_matches('%');
                    match cleaned.parse::<f32>() {
                        Ok(d) if d.is_finite() && d >= 0.0 => {
                            let frac = if v.trim().ends_with('%') || d > 1.0 {
                                d / 100.0
                            } else {
                                d
                            };
                            density = Some(frac.clamp(0.0, 1.0));
                        }
                        _ => {
                            errln!("error: invalid --density '{v}'");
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
                Ok(v) => match v.parse::<usize>() {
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
            "--layer" => match take_val("--layer", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(l) if l.is_finite() && l >= 0.05 => layer = Some(l.clamp(0.05, 0.6)),
                    _ => {
                        errln!("error: invalid --layer '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--supports" => {
                supports = Some(true);
                i += 1;
            }
            "--no-supports" => {
                supports = Some(false);
                i += 1;
            }
            "--support-style" => {
                match take_val("--support-style", &mut i).and_then(|v| parse_support_style(&v)) {
                    Ok(s) => support_style = Some(s),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--seam-style" => {
                match take_val("--seam-style", &mut i).and_then(|v| parse_seam_style(&v)) {
                    Ok(s) => seam_style = Some(s),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--scarf-len" => match take_val("--scarf-len", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(len) if len.is_finite() && len > 0.5 => {
                        scarf_len = Some(len.clamp(2.0, 25.0));
                    }
                    _ => {
                        errln!("error: invalid --scarf-len '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--reinforce-fea" => {
                reinforce_fea = true;
                i += 1;
            }
            "--auto-orient" => {
                auto_orient = true;
                i += 1;
            }
            "--pre-warp" => {
                pre_warp = true;
                i += 1;
            }
            "--mouse-ears" => {
                mouse_ears = true;
                i += 1;
            }
            "--multi-material" => match take_val("--multi-material", &mut i) {
                Ok(v) => match v.parse::<usize>() {
                    Ok(n) if (1..=8).contains(&n) => multi_material = Some(n),
                    _ => {
                        errln!("error: invalid --multi-material '{v}' (expected integer 1..8)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--seam-away" => match take_val("--seam-away", &mut i) {
                Ok(v) => seam_away.push(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--printer" => {
                match take_val("--printer", &mut i).and_then(|v| parse_printer_flavor(&v)) {
                    Ok(f) => printer_flavor = Some(f),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--cal" => match take_val("--cal", &mut i) {
                Ok(v) => cal_path = Some(PathBuf::from(v)),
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
                errln!("error: unknown option '{a}' for slice");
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
            "usage: parts slice <file> [--infill gyroid|grid] [--density 0.20] [--walls 3] [--layer 0.20] [--supports|--no-supports] [--support-style grid|tree] [--seam-style aligned|scarf] [--scarf-len 8.0] [--seam-away <face>...] [--reinforce-fea] [--auto-orient] [--multi-material <N>] [--printer bambu|klipper] [--cal <cal.toml>] [--param k=v ...] [--json] [-o <out.gcode>]"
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

    let mut opts = SliceOptions::for_doc(&doc);
    if let Some(ref cp) = cal_path {
        let cal = match parts_proof::load_calibration(cp) {
            Ok(c) => c,
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        };
        apply_cal_to_slice_options(&mut opts, &cal);
    }
    if let Some(p) = infill {
        opts.infill_pattern = p;
    }
    if let Some(d) = density {
        opts.infill_density = d;
    }
    if let Some(w) = walls {
        opts.wall_loops = w;
    }
    if let Some(l) = layer {
        opts.layer_height_mm = l;
    }
    if let Some(s) = supports {
        opts.supports = s;
    }
    if let Some(ss) = support_style {
        opts.support_style = ss;
        if supports.is_none() && ss == SupportStyle::Tree {
            opts.supports = true;
        }
    }
    if let Some(ss) = seam_style {
        opts.seam_style = ss;
    }
    if let Some(len) = scarf_len {
        opts.scarf_length_mm = len;
    }
    if let Some(n) = multi_material {
        opts.multi_material_colors = n;
    }
    if let Some(f) = printer_flavor {
        opts.printer_flavor = f;
    }
    for face in seam_away {
        if !opts
            .protected_seam_faces
            .iter()
            .any(|existing| existing.eq_ignore_ascii_case(&face))
        {
            opts.protected_seam_faces.push(face);
        }
    }

    let fea_zones = if reinforce_fea || auto_orient {
        let fea_cfg = FeaConfig {
            material: FilamentKind::from_material_str(&doc.material),
            wall_loops: opts.wall_loops.max(1) as u32,
            infill_density: opts.infill_density.clamp(0.15, 1.0),
            ..FeaConfig::default()
        };
        let fea = parts_sim::solve_h8_mesh_fea(&doc, &mesh, &fea_cfg);
        fea.stress_field.zones
    } else {
        Vec::new()
    };

    if reinforce_fea {
        opts.stress_zones = fea_zones.clone();
    }
    let orient_rec = auto_orient.then(|| parts_fab::recommend_orientation(&mesh, &fea_zones));

    let (working_mesh, warp_lift_mm, prewarp_comp): (
        SceneMesh,
        Option<f32>,
        Option<WarpCompensationReport>,
    ) = if pre_warp {
        let warp = multiphysics::run_warpage(&doc, &mesh);
        let samples = multiphysics::warp_report_to_fab_samples(&warp);
        let (comp_mesh, comp_rep) = parts_fab::apply_inverse_prewarp_to_mesh(&mesh, &samples, 1.5);
        (comp_mesh, Some(warp.max_corner_lift_mm), Some(comp_rep))
    } else {
        (mesh.clone(), None, None)
    };

    let mut build = parts_fab::slice_model(&doc, &working_mesh, &opts);

    let mut placed_ears: Vec<MouseEarDisk> = Vec::new();
    if mouse_ears {
        let mut raw_ears = parts_fab::generate_anti_warp_mouse_ears(
            &working_mesh,
            115.0,
            6.0,
            opts.layer_height_mm,
        );
        if raw_ears.is_empty() {
            // Rounded corners (e.g. R3.5 mm base flange fillets) use a slightly wider corner threshold
            raw_ears = parts_fab::generate_anti_warp_mouse_ears(
                &working_mesh,
                165.0,
                6.0,
                opts.layer_height_mm,
            );
        }
        let first_plate = build.plates.first();
        for mut ear in raw_ears {
            if let Some(plate) = first_plate {
                let offset = plate
                    .placements
                    .iter()
                    .find(|pl| pl.part_id == ear.part_id || pl.part_name == ear.part_name)
                    .or_else(|| plate.placements.first())
                    .map(|pl| pl.offset_xy)
                    .unwrap_or([plate.plate_mm[0] * 0.5, plate.plate_mm[1] * 0.5]);
                ear.center_xy[0] =
                    (ear.center_xy[0] + offset[0]).clamp(8.0, plate.plate_mm[0] - 8.0);
                ear.center_xy[1] =
                    (ear.center_xy[1] + offset[1]).clamp(8.0, plate.plate_mm[1] - 8.0);
            }
            placed_ears.push(ear);
        }
        if !placed_ears.is_empty() {
            let ears_gcode = parts_fab::mouse_ears_to_gcode(&placed_ears, opts.nozzle_mm, 1200.0);
            if let Some(pos) = build.gcode.find("; LAYER:0") {
                build.gcode.insert_str(pos, &ears_gcode);
            } else {
                build.gcode.push_str(&ears_gcode);
            }
        }
    }

    if let Some(ref out_p) = out_path
        && let Err(e) = write_output_file(out_p, build.gcode.as_bytes())
    {
        errln!("error: {e}");
        return 2;
    }

    if json {
        let payload = SliceCliJson {
            file: &file,
            title: &doc.title,
            out: out_path.as_ref().map(|p| p.display().to_string()),
            infill_pattern: infill_label(opts.infill_pattern),
            infill_density: opts.infill_density,
            wall_loops: opts.wall_loops,
            layer_height_mm: opts.layer_height_mm,
            supports: opts.supports,
            support_style: support_style_label(opts.support_style),
            seam_style: seam_style_label(opts.seam_style),
            scarf_length_mm: opts.scarf_length_mm,
            reinforce_fea,
            stress_zone_count: opts.stress_zones.len(),
            printer_flavor: flavor_label(opts.printer_flavor),
            total_layers: build.total_layers,
            plate_count: build.plates.len(),
            plates: &build.plates,
            total_arcs: build.total_arcs,
            g2_g3_arcs: build.oracle.g2_g3_arcs,
            max_arc_error_mm: build.oracle.max_arc_error_mm,
            peak_flow_mm3_s: build.oracle.peak_flow_mm3_s,
            total_mass_g: build.total_mass_g,
            est_print_time_sec: build.est_print_time_sec,
            total_reinforced_moves: build.total_reinforced_moves,
            scarf_seams: build.oracle.scarf_seams,
            tree_branch_count: build.tree_branch_count,
            purge: &build.purge,
            auto_orient: orient_rec.as_ref(),
            pre_warp_applied: pre_warp,
            warp_max_corner_lift_mm: warp_lift_mm,
            prewarp_comp: prewarp_comp.as_ref(),
            mouse_ear_count: placed_ears.len(),
            mouse_ears: &placed_ears,
            gcode_bytes: build.gcode.len(),
            passed: build.oracle.passed,
            oracle: &build.oracle,
        };
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize slice report: {e}");
                return 2;
            }
        }
    } else {
        let mins = (build.est_print_time_sec / 60.0).round() as u32;
        outln!(
            "Sliced {} ({} · {} · {:.0}% infill · {} walls · {} supports · {} seams)",
            doc.title,
            flavor_label(opts.printer_flavor),
            infill_label(opts.infill_pattern),
            opts.infill_density * 100.0,
            opts.wall_loops,
            support_style_label(opts.support_style),
            seam_style_label(opts.seam_style)
        );
        outln!(
            "  Layers:           {} ({:.2} mm) across {} plate(s)",
            build.total_layers,
            opts.layer_height_mm,
            build.plates.len()
        );
        outln!(
            "  Arcs:             {} G2/G3 arcs (max radial error {:.5} mm)",
            build.oracle.g2_g3_arcs,
            build.oracle.max_arc_error_mm
        );
        outln!(
            "  Flow/Mass:        peak {:.2} mm³/s · {:.1} g · ~{} min ({:.0} s)",
            build.oracle.peak_flow_mm3_s,
            build.total_mass_g,
            mins,
            build.est_print_time_sec
        );
        outln!("  Reinforced moves: {}", build.total_reinforced_moves);
        outln!("  Scarf seams:      {}", build.oracle.scarf_seams);
        outln!("  Tree branches:    {}", build.tree_branch_count);
        outln!(
            "  Purge waste (g):  {:.2} ({} tool(s), {} swap(s))",
            build.purge.total_purge_g,
            build.purge.tool_count,
            build.purge.tool_swaps
        );
        if let Some(ref rec) = orient_rec {
            outln!("  Auto-Orient:      {}", rec.summary);
        }
        if let Some(ref comp) = prewarp_comp {
            outln!(
                "  Inverse Pre-Warp: applied (predicted lift {:.3} mm · max Z comp {:.3} mm · {} verts)",
                warp_lift_mm.unwrap_or(0.0),
                comp.max_applied_z_comp_mm,
                comp.compensated_vertices
            );
        }
        if mouse_ears {
            outln!(
                "  Anti-Warp Ears:   {} corner mouse-ear disk(s)",
                placed_ears.len()
            );
        }
        outln!(
            "  Oracle:           {} (bounds={}, exclusion={}, flow={}, seam={})",
            if build.oracle.passed { "PASS" } else { "FAIL" },
            build.oracle.bed_bounds_violations,
            build.oracle.exclusion_zone_violations,
            build.oracle.flow_violations,
            build.oracle.protected_seam_violations
        );
        if !build.oracle.errors.is_empty() {
            for err in build.oracle.errors.iter().take(8) {
                errln!("  oracle error: {err}");
            }
        }
        if let Some(ref out_p) = out_path {
            outln!(
                "  Output:           {} ({} bytes)",
                out_p.display(),
                build.gcode.len()
            );
        }
    }

    if build.oracle.passed { 0 } else { 1 }
}

pub(super) fn cmd_bom(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut format: Option<String> = None;
    let mut overrides = BTreeMap::new();
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        if let Some(v) = raw_arg.strip_prefix("--format=") {
            format = Some(v.to_ascii_lowercase());
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--param=") {
            match parse_param_kv(v) {
                Ok((k, val)) => {
                    overrides.insert(k, val);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            }
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--out=") {
            out_path = Some(PathBuf::from(v));
            i += 1;
            continue;
        }

        match raw_arg {
            "-h" | "--help" => {
                outln!(
                    "usage: parts bom <file> [--format toml|csv|md] [--param k=v ...] [-o <path>]"
                );
                return 0;
            }
            "--format" | "-f" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --format requires toml|csv|md");
                    return 2;
                };
                format = Some(v.to_ascii_lowercase());
                i += 2;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    errln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, val)) => {
                        overrides.insert(k, val);
                    }
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: -o requires an output path");
                    return 2;
                };
                out_path = Some(PathBuf::from(v));
                i += 2;
            }
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for bom");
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
        errln!("usage: parts bom <file> [--format toml|csv|md] [--param k=v ...] [-o <path>]");
        return 2;
    };

    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
        })
        .unwrap_or_else(|| "toml".into());

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
    let body = match fmt.as_str() {
        "toml" => parts_fab::export_bom_toml(&fab, &doc),
        "csv" => parts_fab::export_bom_csv(&fab),
        "md" | "markdown" => parts_fab::export_bom_markdown(&fab, &doc),
        other => {
            errln!("error: unsupported BOM format '{other}' (expected toml|csv|md)");
            return 2;
        }
    };

    if let Some(ref out_p) = out_path {
        if let Err(e) = write_output_file(out_p, body.as_bytes()) {
            errln!("error: {e}");
            return 2;
        }
        outln!(
            "Wrote BOM ({} · {} items · €{:.2}) -> {}",
            fmt.to_ascii_uppercase(),
            fab.bom.len(),
            fab.total_cost_eur,
            out_p.display()
        );
    } else {
        out!("{body}");
    }
    0
}

pub(super) fn cmd_dispatch(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut bambu_host: Option<String> = None;
    let mut access_code: Option<String> = None;
    let mut serial: Option<String> = None;
    let mut klipper_url: Option<String> = None;
    let mut api_key: Option<String> = None;
    let mut start_print = false;
    let mut dry_run = false;
    let mut infill: Option<InfillPattern> = None;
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
                    "usage: parts dispatch <file> (--bambu <host> --access-code <code> --serial <sn> | --klipper <url> [--api-key <key>]) [--start] [--dry-run] [--infill gyroid|grid] [--json]"
                );
                return 0;
            }
            "--bambu" => match take_val("--bambu", &mut i) {
                Ok(v) => bambu_host = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--access-code" => match take_val("--access-code", &mut i) {
                Ok(v) => access_code = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--serial" => match take_val("--serial", &mut i) {
                Ok(v) => serial = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--klipper" => match take_val("--klipper", &mut i) {
                Ok(v) => klipper_url = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--api-key" => match take_val("--api-key", &mut i) {
                Ok(v) => api_key = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--start" => {
                start_print = true;
                i += 1;
            }
            "--dry-run" => {
                dry_run = true;
                i += 1;
            }
            "--infill" => match take_val("--infill", &mut i).and_then(|v| parse_infill_pattern(&v))
            {
                Ok(p) => infill = Some(p),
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
                errln!("error: unknown option '{a}' for dispatch");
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
            "usage: parts dispatch <file> (--bambu <host> --access-code <code> --serial <sn> | --klipper <url> [--api-key <key>]) [--start] [--dry-run] [--infill gyroid|grid] [--json]"
        );
        return 2;
    };

    let target = match (bambu_host, klipper_url) {
        (Some(_), Some(_)) => {
            errln!("error: specify either --bambu or --klipper, not both");
            return 2;
        }
        (Some(host), None) => {
            let Some(code) = access_code else {
                errln!("error: --bambu requires --access-code <code>");
                return 2;
            };
            let Some(sn) = serial else {
                errln!("error: --bambu requires --serial <sn>");
                return 2;
            };
            PrinterTarget::BambuLan {
                host,
                access_code: code,
                serial: sn,
            }
        }
        (None, Some(base_url)) => PrinterTarget::KlipperMoonraker { base_url, api_key },
        (None, None) => {
            errln!("error: dispatch requires either --bambu <host> or --klipper <url>");
            return 2;
        }
    };

    let (filename, gcode) = if file.to_ascii_lowercase().ends_with(".gcode") {
        let content = match std::fs::read_to_string(&file) {
            Ok(s) => s,
            Err(e) => {
                errln!("error: failed to read G-code file '{file}': {e}");
                return 2;
            }
        };
        let fname = Path::new(&file)
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("model.gcode")
            .to_string();
        (fname, content)
    } else {
        let (doc, mesh, _) = match load_model_for_cli(&file, &BTreeMap::new()) {
            Ok(x) => x,
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        };
        let mut opts = SliceOptions::for_doc(&doc);
        opts.printer_flavor = match &target {
            PrinterTarget::BambuLan { .. } => PrinterFlavor::BambuP1S,
            PrinterTarget::KlipperMoonraker { .. } => PrinterFlavor::Klipper,
        };
        if let Some(p) = infill {
            opts.infill_pattern = p;
        }
        let build = parts_fab::slice_model(&doc, &mesh, &opts);
        if !build.oracle.passed {
            if json {
                let payload = serde_json::json!({
                    "dispatched": false,
                    "oracle_passed": false,
                    "errors": build.oracle.errors,
                });
                if let Ok(s) = serde_json::to_string_pretty(&payload) {
                    outln!("{s}");
                }
            } else {
                errln!(
                    "error: G-code oracle failed ({} error(s)); aborting dispatch",
                    build.oracle.errors.len()
                );
                for err in build.oracle.errors.iter().take(6) {
                    errln!("  {err}");
                }
            }
            return 1;
        }
        let stem = Path::new(&file)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("model");
        (format!("{stem}.gcode"), build.gcode)
    };

    let result = match parts_fab::dispatch_gcode(&target, &filename, &gcode, start_print, dry_run) {
        Ok(r) => r,
        Err(e) => {
            errln!("error: dispatch failed: {e}");
            return 1;
        }
    };

    if json {
        match serde_json::to_string_pretty(&result) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize dispatch result: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "Dispatched {} -> {} ({})",
            result.filename,
            result.endpoint,
            result.target_kind
        );
        outln!(
            "  bytes={} · dry_run={} · status={}",
            result.bytes_sent,
            result.dry_run,
            result.status
        );
    }
    0
}

#[derive(Serialize)]
struct BundleCliJson {
    out_dir: String,
    #[serde(flatten)]
    manifest: parts_fab::BuildBundleManifest,
}

pub(super) fn cmd_bundle(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut cal_path: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();
    let mut out_dir: Option<PathBuf> = None;
    let mut json = output::has_json_flag(args);

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        if let Some(v) = raw_arg.strip_prefix("--cal=") {
            cal_path = Some(PathBuf::from(v));
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--param=") {
            match parse_param_kv(v) {
                Ok((k, val)) => {
                    overrides.insert(k, val);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            }
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--out=") {
            out_dir = Some(PathBuf::from(v));
            i += 1;
            continue;
        }

        match raw_arg {
            "-h" | "--help" => {
                outln!(
                    "usage: parts bundle <file> [--cal <cal.toml>] [--param k=v ...] [-o <out_dir>] [--json]"
                );
                return 0;
            }
            "--cal" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --cal requires a path");
                    return 2;
                };
                cal_path = Some(PathBuf::from(v));
                i += 2;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    errln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, val)) => {
                        overrides.insert(k, val);
                    }
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: -o requires an output directory");
                    return 2;
                };
                out_dir = Some(PathBuf::from(v));
                i += 2;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for bundle");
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
            "usage: parts bundle <file> [--cal <cal.toml>] [--param k=v ...] [-o <out_dir>] [--json]"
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

    let cal = match cal_path {
        Some(ref cp) => match parts_proof::load_calibration(cp) {
            Ok(c) => c,
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        },
        None => parts_proof::default_calibration(),
    };

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }
    let proof = parts_proof::evaluate(&doc, &mesh, &effective, &cal);
    let proof_json = match serde_json::to_string_pretty(&proof) {
        Ok(s) => s,
        Err(e) => {
            errln!("error: failed to serialize proof report: {e}");
            return 2;
        }
    };

    let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
    let mut opts = SliceOptions::for_doc(&doc);
    apply_cal_to_slice_options(&mut opts, &cal);
    let build = parts_fab::slice_model(&doc, &mesh, &opts);

    let out_dir = out_dir.unwrap_or_else(|| {
        let stem = Path::new(&file)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("model");
        PathBuf::from("exports").join(format!("{stem}-bundle"))
    });

    let manifest =
        match parts_fab::export_build_bundle(&out_dir, &doc, &mesh, &fab, &build, &proof_json) {
            Ok(m) => m,
            Err(e) => {
                errln!("error: bundle export failed: {e}");
                return 2;
            }
        };

    if json {
        let payload = BundleCliJson {
            out_dir: out_dir.display().to_string(),
            manifest,
        };
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize bundle manifest: {e}");
                return 2;
            }
        }
        return if payload.manifest.proof_passed && payload.manifest.gcode_oracle_passed {
            0
        } else {
            1
        };
    }

    outln!(
        "Exported offline {} bundle -> {}",
        manifest.schema,
        out_dir.display()
    );
    outln!("  Model:  {}", manifest.model_title);
    outln!("  Files:  {}", manifest.files.join(", "));
    outln!(
        "  Totals: {:.1} g · €{:.2} · proof={} · gcode_oracle={}",
        manifest.total_mass_g,
        manifest.total_cost_eur,
        if manifest.proof_passed {
            "PASS"
        } else {
            "FAIL"
        },
        if manifest.gcode_oracle_passed {
            "PASS"
        } else {
            "FAIL"
        }
    );
    if manifest.proof_passed && manifest.gcode_oracle_passed {
        0
    } else {
        1
    }
}

pub(super) fn cmd_packs(args: &[String]) -> i32 {
    let mut dir: Option<PathBuf> = None;
    let mut json = output::has_json_flag(args);

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        if let Some(v) = raw_arg.strip_prefix("--dir=") {
            dir = Some(PathBuf::from(v));
            i += 1;
            continue;
        }
        match raw_arg {
            "-h" | "--help" => {
                outln!("usage: parts packs [--dir <path>] [--json]");
                return 0;
            }
            "--dir" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --dir requires a directory path");
                    return 2;
                };
                dir = Some(PathBuf::from(v));
                i += 2;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for packs");
                return 2;
            }
            other => {
                errln!("error: unexpected argument '{other}'");
                return 2;
            }
        }
    }

    let mut entries = parts_lang::hardware::load_all_hardware_packs(dir.as_deref());
    if let Some(ref custom_dir) = dir {
        if !custom_dir.exists() {
            errln!(
                "error: hardware pack directory does not exist: {}",
                custom_dir.display()
            );
            return 2;
        }
        // Also support passing a pack directory directly (not only a parent containing `hardware-packs/`).
        if !custom_dir.join("hardware-packs").is_dir()
            && let Ok(direct_entries) = parts_lang::hardware::load_hardware_pack_dir(custom_dir)
            && !direct_entries.is_empty()
        {
            let mut merged: BTreeMap<String, parts_lang::hardware::HardwarePackEntry> =
                entries.into_iter().map(|e| (e.sku.clone(), e)).collect();
            for entry in direct_entries {
                merged.insert(entry.sku.clone(), entry);
            }
            entries = merged.into_values().collect();
        }
    }

    if json {
        match serde_json::to_string_pretty(&entries) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize hardware packs: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "Open Hardware Packs ({} · {} SKUs)",
            parts_lang::hardware::HARDWARE_PACK_SCHEMA,
            entries.len()
        );
        outln!(
            "{:<22} {:<9} {:<20} {:<22} {:<15} LABEL",
            "SKU",
            "CATEGORY",
            "OD TOL (mm)",
            "FDM BORE (mm)",
            "FIT CLASS"
        );
        outln!("{}", "-".repeat(118));
        for e in &entries {
            let od_s = format!(
                "{:.2} [{:.3}..{:.3}]",
                e.od_mm.nominal, e.od_mm.min, e.od_mm.max
            );
            let bore_s = format!(
                "{:.2} [{:.2}..{:.2}]",
                e.fdm_bore.recommended_bore_mm.nominal,
                e.fdm_bore.recommended_bore_mm.min,
                e.fdm_bore.recommended_bore_mm.max
            );
            outln!(
                "{:<22} {:<9} {:<20} {:<22} {:<15} {}",
                truncate_str(&e.sku, 22),
                truncate_str(&e.category, 9),
                truncate_str(&od_s, 20),
                truncate_str(&bore_s, 22),
                truncate_str(&e.fdm_bore.fit_class, 15),
                e.label
            );
        }
    }
    0
}

// ============================================================================
// Phase 3 Simulation, Orthotropic H8 FEA & Assembly Guide Subcommands
// ============================================================================

pub(super) fn cmd_guide(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut format: Option<String> = None;
    let mut overrides = BTreeMap::new();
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
                outln!("usage: parts guide <file> [--format md|pdf] [--param k=v ...] [-o <path>]");
                return 0;
            }
            "--format" | "-f" => match take_val("--format", &mut i) {
                Ok(v) => format = Some(v.to_ascii_lowercase()),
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
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for guide");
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
        errln!("usage: parts guide <file> [--format md|pdf] [--param k=v ...] [-o <path>]");
        return 2;
    };

    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
        })
        .unwrap_or_else(|| "md".into());

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let fea_cfg = FeaConfig {
        material: FilamentKind::from_material_str(&doc.material),
        ..FeaConfig::default()
    };
    let fea = parts_sim::solve_h8_mesh_fea(&doc, &mesh, &fea_cfg);
    let orient = parts_fab::recommend_orientation(&mesh, &fea.stress_field.zones);
    let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
    let guide = parts_fab::build_assembly_guide(&doc, &mesh, &fab, Some(&orient));

    match fmt.as_str() {
        "md" | "markdown" => {
            let md = parts_fab::export_guide_markdown(&guide);
            if let Some(ref out_p) = out_path {
                if let Err(e) = write_output_file(out_p, md.as_bytes()) {
                    errln!("error: {e}");
                    return 2;
                }
                outln!(
                    "Wrote Assembly Guide (MD · {} steps · {} BOM items · {} bytes) -> {}",
                    guide.steps.len(),
                    guide.bom.len(),
                    md.len(),
                    out_p.display()
                );
            } else {
                out!("{md}");
            }
            0
        }
        "pdf" => {
            let pdf_bytes = parts_fab::export_guide_pdf(&guide, &mesh);
            let out_p = out_path.unwrap_or_else(|| {
                let stem = Path::new(&file)
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("model");
                PathBuf::from("exports").join(format!("{stem}-guide.pdf"))
            });
            if let Err(e) = write_output_file(&out_p, &pdf_bytes) {
                errln!("error: {e}");
                return 2;
            }
            outln!(
                "Wrote Assembly Guide (PDF · {} steps · {} BOM items · {} bytes) -> {}",
                guide.steps.len(),
                guide.bom.len(),
                pdf_bytes.len(),
                out_p.display()
            );
            0
        }
        other => {
            errln!("error: unsupported guide format '{other}' (expected md|pdf)");
            2
        }
    }
}

// ============================================================================
// Phase 4 v1.0 CLI Subcommands: `cnc`, `fit`, `unfold`, `urdf`
// ============================================================================
