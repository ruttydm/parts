#![forbid(unsafe_code)]

//! Metrology, spool strength calibration, CNC DFM, and ISO 286 fit CLI commands:
//! `calibrate`, `cnc`, `fit`.

use super::output::{self, errln, outln};
use super::{
    load_model_for_cli, parse_cnc_fit_arg, parse_cnc_material, parse_cnc_mode, parse_param_kv,
    write_output_file,
};
use crate::state::export_mesh_to_path;
use parts_fab::SliceOptions;
use parts_lang::{ModelKind, PartDoc};
use parts_proof::{
    BoreCalibration, CalibrationProfile, CncDfmConfig, CncMachineMode, CncMaterial, Severity,
    SpoolStrengthMeasurement, StrengthCouponSpec,
};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

fn today_iso_date() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    // Howard Hinnant civil-from-days algorithm (UTC, zero external dependencies).
    let z = secs.div_euclid(86_400) + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = if m <= 2 { y + 1 } else { y };
    format!("{year:04}-{m:02}-{d:02}")
}

fn slugify_coupon_token(s: &str) -> String {
    let mut out = String::new();
    let mut prev_dash = false;
    for ch in s.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_dash = false;
        } else if !prev_dash && !out.is_empty() {
            out.push('-');
            prev_dash = true;
        }
    }
    out.trim_end_matches('-').to_string()
}

fn coupon_part_doc(printer: &str, material: &str, nozzle_mm: f32) -> PartDoc {
    PartDoc {
        source_path: None,
        title: format!("5-Minute Calibration Coupon ({printer})"),
        model_kind: ModelKind::Declarative,
        source: format!(
            "parts 1\nname = \"5-Minute Calibration Coupon\"\nprinter = \"{printer}\"\nmaterial = \"{material}\"\nnozzle = {nozzle_mm:.2} mm\nlayer = 0.20 mm\n"
        ),
        params: Vec::new(),
        bought: Vec::new(),
        must_rules: Vec::new(),
        printer_profile: printer.to_string(),
        material: material.to_string(),
        nozzle_mm,
        layer_mm: 0.20,
        face_source_lines: BTreeMap::new(),
        unit_errors: Vec::new(),
        ref_errors: Vec::new(),
        heat_sources: Vec::new(),
        fans: Vec::new(),
        magnets: Vec::new(),
        motors: Vec::new(),
        sheet_decls: Vec::new(),
        joints: Vec::new(),
        ..PartDoc::default()
    }
}

pub(super) fn cmd_calibrate(args: &[String]) -> i32 {
    let Some(sub) = args.first().map(String::as_str) else {
        errln!("usage: parts calibrate generate|record|show|strength [options]");
        return 2;
    };
    match sub {
        "-h" | "--help" => {
            outln!(
                "usage:\n  parts calibrate generate [--printer <name>] [--material <mat>] [--nozzle <mm>] [--format 3mf|step|stl|gcode] [-o <path>]\n  parts calibrate record --printer <name> --material <mat> [--nozzle 0.4] [--layer 0.20] --vertical-undersize <mm> [--vertical-rep 0.04] [--horizontal-undersize <mm>] [--horizontal-rep 0.06] [--angled-undersize <mm>] [--angled-rep 0.05] [--outer-offset 0.04] [--date YYYY-MM-DD] [-o <cal.toml>]\n  parts calibrate show [<cal.toml>] [--json]\n  parts calibrate strength generate [--format step|3mf] [-o <path>]\n  parts calibrate strength record --printer <p> --material <m> --xy-n <F> --z-n <F> [--xy-def <mm>] [--z-def <mm>] [--json] [-o <spool.toml>]"
            );
            0
        }
        "generate" => cmd_calibrate_generate(&args[1..]),
        "record" => cmd_calibrate_record(&args[1..]),
        "show" => cmd_calibrate_show(&args[1..]),
        "strength" => cmd_calibrate_strength(&args[1..]),
        other => {
            errln!(
                "error: unknown calibrate subcommand '{other}' (expected generate|record|show|strength)"
            );
            2
        }
    }
}

fn cmd_calibrate_generate(args: &[String]) -> i32 {
    let mut printer = "Bambu Lab P1S".to_string();
    let mut material = "PETG".to_string();
    let mut nozzle_mm = 0.4_f32;
    let mut format: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(v) = arg.strip_prefix("--printer=") {
            printer = v.to_string();
            i += 1;
            continue;
        }
        if let Some(v) = arg.strip_prefix("--material=") {
            material = v.to_string();
            i += 1;
            continue;
        }
        if let Some(v) = arg.strip_prefix("--nozzle=") {
            match v.parse::<f32>() {
                Ok(n) if n.is_finite() && n > 0.1 => nozzle_mm = n,
                _ => {
                    errln!("error: invalid --nozzle '{v}'");
                    return 2;
                }
            }
            i += 1;
            continue;
        }
        if let Some(v) = arg.strip_prefix("--format=") {
            format = Some(v.to_ascii_lowercase());
            i += 1;
            continue;
        }
        if let Some(v) = arg.strip_prefix("--out=") {
            out_path = Some(PathBuf::from(v));
            i += 1;
            continue;
        }

        match arg {
            "-h" | "--help" => {
                outln!(
                    "usage: parts calibrate generate [--printer <name>] [--material <mat>] [--nozzle <mm>] [--format 3mf|step|stl|gcode] [-o <path>]"
                );
                return 0;
            }
            "--printer" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --printer requires a value");
                    return 2;
                };
                printer = v.clone();
                i += 2;
            }
            "--material" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --material requires a value");
                    return 2;
                };
                material = v.clone();
                i += 2;
            }
            "--nozzle" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --nozzle requires a float in mm");
                    return 2;
                };
                match v.parse::<f32>() {
                    Ok(n) if n.is_finite() && n > 0.1 => nozzle_mm = n,
                    _ => {
                        errln!("error: invalid --nozzle '{v}'");
                        return 2;
                    }
                }
                i += 2;
            }
            "--format" | "-f" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --format requires 3mf|step|stl|gcode");
                    return 2;
                };
                format = Some(v.to_ascii_lowercase());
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
            other => {
                errln!("error: unknown option '{other}' for calibrate generate");
                return 2;
            }
        }
    }

    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
        })
        .unwrap_or_else(|| "3mf".into());

    let out_path = out_path
        .unwrap_or_else(|| PathBuf::from("exports").join(format!("calibration-coupon.{fmt}")));

    let mesh = parts_proof::build_calibration_coupon(&printer, nozzle_mm);

    if fmt == "gcode" {
        let doc = coupon_part_doc(&printer, &material, nozzle_mm);
        let mut opts = SliceOptions::for_doc(&doc);
        opts.nozzle_mm = nozzle_mm.clamp(0.2, 1.2);
        opts.supports = false; // Calibration coupon tests native 14 mm bridging support-free
        let build = parts_fab::slice_model(&doc, &mesh, &opts);
        if let Err(e) = write_output_file(&out_path, build.gcode.as_bytes()) {
            errln!("error: {e}");
            return 2;
        }
        outln!(
            "Generated calibration coupon G-code ({printer} · {material} · {nozzle_mm:.2} mm) -> {}",
            out_path.display()
        );
        outln!(
            "  {} layers · {} G2/G3 arcs · arc err {:.5} mm · {:.1} g · oracle: {}",
            build.total_layers,
            build.oracle.g2_g3_arcs,
            build.oracle.max_arc_error_mm,
            build.total_mass_g,
            if build.oracle.passed { "PASS" } else { "FAIL" }
        );
        return if build.oracle.passed { 0 } else { 1 };
    }

    if let Err(e) = export_mesh_to_path(&mesh, &fmt, &out_path) {
        errln!("error: failed to export calibration coupon: {e}");
        return 2;
    }
    outln!(
        "Generated calibration coupon ({printer} · {material} · {nozzle_mm:.2} mm · {}) -> {}",
        fmt.to_ascii_uppercase(),
        out_path.display()
    );
    0
}

fn cmd_calibrate_record(args: &[String]) -> i32 {
    let mut printer: Option<String> = None;
    let mut material: Option<String> = None;
    let mut nozzle_mm = 0.4_f32;
    let mut layer_mm = 0.20_f32;
    let mut vertical_undersize: Option<f32> = None;
    let mut vertical_rep = 0.04_f32;
    let mut horizontal_undersize: Option<f32> = None;
    let mut horizontal_rep = 0.06_f32;
    let mut angled_undersize: Option<f32> = None;
    let mut angled_rep = 0.05_f32;
    let mut outer_offset = 0.04_f32;
    let mut date: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut json = output::has_json_flag(args);

    let parse_f32_flag = |flag: &str, raw: &str| -> Result<f32, String> {
        let v = raw
            .parse::<f32>()
            .map_err(|_| format!("invalid float '{raw}' for {flag}"))?;
        if !v.is_finite() {
            return Err(format!("non-finite float '{raw}' for {flag}"));
        }
        Ok(v)
    };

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
                    "usage: parts calibrate record --printer <name> --material <mat> [--nozzle 0.4] [--layer 0.20] --vertical-undersize <mm> [--vertical-rep 0.04] [--horizontal-undersize <mm>] [--horizontal-rep 0.06] [--angled-undersize <mm>] [--angled-rep 0.05] [--outer-offset 0.04] [--date YYYY-MM-DD] [-o <cal.toml>]"
                );
                return 0;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "--printer" => match take_val("--printer", &mut i) {
                Ok(v) => printer = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--material" => match take_val("--material", &mut i) {
                Ok(v) => material = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--nozzle" => {
                match take_val("--nozzle", &mut i).and_then(|v| parse_f32_flag("--nozzle", &v)) {
                    Ok(v) => nozzle_mm = v,
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--layer" => {
                match take_val("--layer", &mut i).and_then(|v| parse_f32_flag("--layer", &v)) {
                    Ok(v) => layer_mm = v,
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--vertical-undersize" => match take_val("--vertical-undersize", &mut i)
                .and_then(|v| parse_f32_flag("--vertical-undersize", &v))
            {
                Ok(v) => vertical_undersize = Some(v.abs()),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--vertical-rep" => match take_val("--vertical-rep", &mut i)
                .and_then(|v| parse_f32_flag("--vertical-rep", &v))
            {
                Ok(v) => vertical_rep = v.abs(),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--horizontal-undersize" => match take_val("--horizontal-undersize", &mut i)
                .and_then(|v| parse_f32_flag("--horizontal-undersize", &v))
            {
                Ok(v) => horizontal_undersize = Some(v.abs()),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--horizontal-rep" => match take_val("--horizontal-rep", &mut i)
                .and_then(|v| parse_f32_flag("--horizontal-rep", &v))
            {
                Ok(v) => horizontal_rep = v.abs(),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--angled-undersize" => match take_val("--angled-undersize", &mut i)
                .and_then(|v| parse_f32_flag("--angled-undersize", &v))
            {
                Ok(v) => angled_undersize = Some(v.abs()),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--angled-rep" => match take_val("--angled-rep", &mut i)
                .and_then(|v| parse_f32_flag("--angled-rep", &v))
            {
                Ok(v) => angled_rep = v.abs(),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--outer-offset" => match take_val("--outer-offset", &mut i)
                .and_then(|v| parse_f32_flag("--outer-offset", &v))
            {
                Ok(v) => outer_offset = v,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--date" => match take_val("--date", &mut i) {
                Ok(v) => date = Some(v),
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
            other => {
                errln!("error: unknown option '{other}' for calibrate record");
                return 2;
            }
        }
    }

    let Some(printer) = printer else {
        errln!("error: --printer is required for `parts calibrate record`");
        return 2;
    };
    let Some(material) = material else {
        errln!("error: --material is required for `parts calibrate record`");
        return 2;
    };
    let Some(v_under) = vertical_undersize else {
        errln!("error: --vertical-undersize is required for `parts calibrate record`");
        return 2;
    };

    let calibrated_date = date.unwrap_or_else(today_iso_date);
    let nozzle_code = (nozzle_mm * 10.0).round() as u32;
    let date_compact: String = calibrated_date
        .chars()
        .filter(char::is_ascii_digit)
        .collect();
    let coupon_id = format!(
        "{}-{}-{:02}-{}",
        slugify_coupon_token(&printer),
        slugify_coupon_token(&material),
        nozzle_code,
        date_compact
    );

    // Strict non-inheritance: horizontal_bore & angled_bore remain `None` unless explicitly recorded!
    let cal = CalibrationProfile {
        name: format!("{printer} · {material} · {nozzle_mm:.2} mm"),
        printer,
        material,
        nozzle_mm,
        layer_mm,
        xy_hole_shrink_mm: v_under,
        xy_outer_growth_mm: outer_offset,
        z_layer_step_mm: layer_mm,
        min_wall_mm: (nozzle_mm * 4.0).max(1.2),
        max_overhang_deg: 48.0,
        calibrated_date,
        vertical_bore: Some(BoreCalibration::new(v_under, vertical_rep)),
        horizontal_bore: horizontal_undersize.map(|u| BoreCalibration::new(u, horizontal_rep)),
        angled_bore: angled_undersize.map(|u| BoreCalibration::new(u, angled_rep)),
        coupon_id,
    };

    let out_path = out_path.unwrap_or_else(|| PathBuf::from("calibration.toml"));
    if let Err(e) = parts_proof::save_calibration(&cal, &out_path) {
        errln!("error: {e}");
        return 2;
    }

    if json {
        match serde_json::to_string_pretty(&cal) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize calibration: {e}");
                return 2;
            }
        }
    } else {
        outln!("Recorded calibration coupon -> {}", out_path.display());
        print_calibration_summary(&cal);
    }
    0
}

fn cmd_calibrate_show(args: &[String]) -> i32 {
    let mut path: Option<PathBuf> = None;
    let mut json = output::has_json_flag(args);

    for arg in args {
        match arg.as_str() {
            "-h" | "--help" => {
                outln!("usage: parts calibrate show [<cal.toml>] [--json]");
                return 0;
            }
            "--json" => json = true,
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for calibrate show");
                return 2;
            }
            pos => {
                if path.is_none() {
                    path = Some(PathBuf::from(pos));
                } else {
                    errln!("error: unexpected argument '{pos}'");
                    return 2;
                }
            }
        }
    }

    let cal = match path {
        Some(ref p) => match parts_proof::load_calibration(p) {
            Ok(c) => c,
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        },
        None => parts_proof::default_calibration(),
    };

    if json {
        match serde_json::to_string_pretty(&cal) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize calibration: {e}");
                return 2;
            }
        }
    } else {
        print_calibration_summary(&cal);
    }
    0
}

fn print_calibration_summary(cal: &CalibrationProfile) {
    let fmt_bore = |b: Option<BoreCalibration>| -> String {
        match b {
            Some(c) => format!("-{:.3} mm (±{:.3} mm)", c.undersize_mm, c.repeatability_mm),
            None => "not calibrated (strict: no cross-orientation inheritance)".into(),
        }
    };
    outln!("Profile:         {}", cal.name);
    if !cal.coupon_id.is_empty() {
        outln!("Coupon ID:       {}", cal.coupon_id);
    }
    outln!(
        "Machine:         {} · {} · Ø{:.2} mm nozzle · {:.2} mm layer",
        cal.printer,
        cal.material,
        cal.nozzle_mm,
        cal.layer_mm
    );
    outln!("Measured Date:   {}", cal.calibrated_date);
    outln!("Vertical Bore:   {}", fmt_bore(cal.vertical_bore));
    outln!("Horizontal Bore: {}", fmt_bore(cal.horizontal_bore));
    outln!("Angled Bore:     {}", fmt_bore(cal.angled_bore));
    outln!("Outer XY Offset: {:+.3} mm", cal.xy_outer_growth_mm);
    outln!(
        "Print Limits:    min wall ≥ {:.2} mm · max overhang ≤ {:.0}°",
        cal.min_wall_mm,
        cal.max_overhang_deg
    );
}

pub(super) fn cmd_cnc(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut mode_opt: Option<CncMachineMode> = None;
    let mut material = CncMaterial::Aluminum6061;
    let mut tool_d_mm: f32 = 3.0;
    let mut fits: Vec<(String, f64, String)> = Vec::new();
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
                    "usage: parts cnc <file> [--mode 3axis|3axis-flip|3plus2|5axis] [--material al6061|al7075|ss304|steel1018|brass360|delrin] [--tool-d <mm>] [--fit <face:diam:spec> ...] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--mode" => match take_val("--mode", &mut i).and_then(|v| parse_cnc_mode(&v)) {
                Ok(m) => mode_opt = Some(m),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--material" => {
                match take_val("--material", &mut i).and_then(|v| parse_cnc_material(&v)) {
                    Ok(m) => material = m,
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--tool-d" => match take_val("--tool-d", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(d) if d.is_finite() && d > 0.2 => tool_d_mm = d,
                    _ => {
                        errln!("error: invalid --tool-d '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--fit" => match take_val("--fit", &mut i).and_then(|v| parse_cnc_fit_arg(&v)) {
                Ok(f) => fits.push(f),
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
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for cnc");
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
            "usage: parts cnc <file> [--mode 3axis|3axis-flip|3plus2|5axis] [--material al6061|al7075|ss304|steel1018|brass360|delrin] [--tool-d <mm>] [--fit <face:diam:spec> ...] [--param k=v ...] [--json]"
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

    if fits.is_empty() && matches!(doc.model_kind, ModelKind::ServoBracket) {
        fits.push(("cnc_base.bearing_bore".into(), 20.0, "H7/g6".into()));
    }
    let mode = mode_opt.unwrap_or(if matches!(doc.model_kind, ModelKind::ServoBracket) {
        CncMachineMode::Indexed3Plus2
    } else {
        CncMachineMode::ThreeAxisTop
    });

    let cfg = CncDfmConfig {
        mode,
        material,
        min_tool_diameter_mm: tool_d_mm,
        max_pocket_ld_ratio: 6.0,
        iso286_fits: fits,
    };
    let report = parts_proof::evaluate_cnc_dfm(&doc, &mesh, &cfg);

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "passed": report.passed,
            "mode": report.mode.as_str(),
            "material": material.as_str(),
            "min_tool_diameter_mm": tool_d_mm,
            "recommended_setups": report.recommended_setups,
            "accessible_face_pct": report.accessible_face_pct,
            "undercut_faces": report.undercut_faces,
            "min_internal_radius_mm": report.min_internal_radius_mm,
            "max_pocket_ld_ratio": report.max_pocket_ld_ratio,
            "min_wall_mm": report.min_wall_mm,
            "iso286_results": report.iso286_results,
            "findings": report.findings,
            "checks": report.checks,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize CNC DFM report: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "CNC DFM: {}  [{} · {} · min Ø{tool_d_mm:.1} mm]",
            doc.title,
            report.mode.as_str(),
            material.as_str()
        );
        outln!("{}", "-".repeat(88));
        outln!(
            "  Status:       {}  ({:.1}% accessible · setups: [{}])",
            if report.passed { "PASS" } else { "FAIL" },
            report.accessible_face_pct,
            report.recommended_setups.join(", ")
        );
        outln!(
            "  Walls/Reach:  min wall {:.2} mm (limit ≥ {:.2} mm) · max pocket L/D {:.2}",
            report.min_wall_mm,
            material.min_wall_mm(),
            report.max_pocket_ld_ratio
        );
        if let Some(r_min) = report.min_internal_radius_mm {
            outln!("  Min Corner R: {r_min:.2} mm");
        }
        for fit in &report.iso286_results {
            outln!("  ISO 286 Fit:  {}", fit.summary);
        }
        for f in &report.findings {
            let tag = match f.severity {
                Severity::Pass => "PASS",
                Severity::Warn => "WARN",
                Severity::Fail => "FAIL",
            };
            outln!("  [{tag}] {}: {}", f.measured, f.detail);
        }
    }

    if report.passed { 0 } else { 1 }
}

pub(super) fn cmd_fit(args: &[String]) -> i32 {
    let mut positional: Vec<String> = Vec::new();
    let mut hole_mm: Option<f64> = None;
    let mut shaft_mm: Option<f64> = None;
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
                    "usage: parts fit <nominal_mm> <spec> [--hole <mm>] [--shaft <mm>] [--json]"
                );
                return 0;
            }
            "--hole" => match take_val("--hole", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(d) if d.is_finite() && d > 0.0 => hole_mm = Some(d),
                    _ => {
                        errln!("error: invalid --hole '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--shaft" => match take_val("--shaft", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(d) if d.is_finite() && d > 0.0 => shaft_mm = Some(d),
                    _ => {
                        errln!("error: invalid --shaft '{v}'");
                        return 2;
                    }
                },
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
                errln!("error: unknown option '{a}' for fit");
                return 2;
            }
            pos => {
                positional.push(pos.to_string());
                i += 1;
            }
        }
    }

    if positional.len() < 2 {
        errln!("usage: parts fit <nominal_mm> <spec> [--hole <mm>] [--shaft <mm>] [--json]");
        return 2;
    }

    let nominal_mm: f64 = match positional[0].parse() {
        Ok(v) if v > 0.0 => v,
        _ => {
            errln!("error: invalid nominal diameter '{}'", positional[0]);
            return 2;
        }
    };
    let spec_str = &positional[1];
    let spec = match parts_proof::parse_iso286_fit(spec_str) {
        Ok(s) => s,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };
    let fit = match parts_proof::evaluate_iso286_fit(nominal_mm, &spec) {
        Ok(f) => f,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let machined_check = if hole_mm.is_some() || shaft_mm.is_some() {
        let h = hole_mm.unwrap_or(0.5 * (fit.hole.min_mm + fit.hole.max_mm));
        let s = shaft_mm.unwrap_or(0.5 * (fit.shaft.min_mm + fit.shaft.max_mm));
        Some(parts_proof::check_machined_fit(nominal_mm, spec_str, h, s))
    } else {
        None
    };

    let passed = machined_check
        .as_ref()
        .is_none_or(|c| c.severity == Severity::Pass);

    if json {
        let payload = serde_json::json!({
            "nominal_mm": fit.nominal_mm,
            "spec": fit.spec.to_string(),
            "fit_class": fit.fit_class.as_str(),
            "hole": {
                "zone": fit.spec.hole.to_string(),
                "upper_dev_um": fit.hole.upper_dev_um,
                "lower_dev_um": fit.hole.lower_dev_um,
                "min_mm": fit.hole.min_mm,
                "max_mm": fit.hole.max_mm,
            },
            "shaft": {
                "zone": fit.spec.shaft.to_string(),
                "upper_dev_um": fit.shaft.upper_dev_um,
                "lower_dev_um": fit.shaft.lower_dev_um,
                "min_mm": fit.shaft.min_mm,
                "max_mm": fit.shaft.max_mm,
            },
            "min_clearance_um": fit.min_clearance_um,
            "max_clearance_um": fit.max_clearance_um,
            "summary": fit.summary,
            "machined_check": machined_check,
            "passed": passed,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize ISO 286 fit: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "ISO 286-2 Fit: Ø{:.2} {}  ({})",
            fit.nominal_mm,
            fit.spec,
            fit.fit_class
        );
        outln!(
            "  Hole  {:<4}: [{:+.1}, {:+.1} µm]  ->  Ø{:.4} .. Ø{:.4} mm",
            fit.spec.hole,
            fit.hole.lower_dev_um,
            fit.hole.upper_dev_um,
            fit.hole.min_mm,
            fit.hole.max_mm
        );
        outln!(
            "  Shaft {:<4}: [{:+.1}, {:+.1} µm]  ->  Ø{:.4} .. Ø{:.4} mm",
            fit.spec.shaft,
            fit.shaft.lower_dev_um,
            fit.shaft.upper_dev_um,
            fit.shaft.min_mm,
            fit.shaft.max_mm
        );
        outln!(
            "  Clearance : [{:+.1}, {:+.1} µm]  ({:+.4} .. {:+.4} mm)",
            fit.min_clearance_um,
            fit.max_clearance_um,
            fit.min_clearance_um * 1e-3,
            fit.max_clearance_um * 1e-3
        );
        if let Some(ref chk) = machined_check {
            outln!(
                "  Measured  : [{}] {}",
                if chk.severity == Severity::Pass {
                    "PASS"
                } else {
                    "FAIL"
                },
                chk.detail
            );
        }
    }

    if passed { 0 } else { 1 }
}

fn cmd_calibrate_strength(args: &[String]) -> i32 {
    let Some(sub) = args.first().map(String::as_str) else {
        errln!(
            "usage:\n  parts calibrate strength generate [--format step|3mf] [-o <path>]\n  parts calibrate strength record --printer <p> --material <m> --xy-n <F> --z-n <F> [--xy-def <mm>] [--z-def <mm>] [--json] [-o <spool.toml>]"
        );
        return 2;
    };
    match sub {
        "-h" | "--help" => {
            outln!(
                "usage:\n  parts calibrate strength generate [--format step|3mf] [-o <path>]\n  parts calibrate strength record --printer <p> --material <m> --xy-n <F> --z-n <F> [--xy-def <mm>] [--z-def <mm>] [--json] [-o <spool.toml>]"
            );
            0
        }
        "generate" => cmd_calibrate_strength_generate(&args[1..]),
        "record" => cmd_calibrate_strength_record(&args[1..]),
        other => {
            errln!(
                "error: unknown calibrate strength subcommand '{other}' (expected generate|record)"
            );
            2
        }
    }
}

fn cmd_calibrate_strength_generate(args: &[String]) -> i32 {
    let mut format: Option<String> = None;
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
            "--format" | "-f" => match take_val("--format", &mut i) {
                Ok(v) => format = Some(v.to_ascii_lowercase()),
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
            other => {
                errln!("error: unknown option '{other}' for calibrate strength generate");
                return 2;
            }
        }
    }

    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
        })
        .unwrap_or_else(|| "step".into());
    let out_path = out_path
        .unwrap_or_else(|| PathBuf::from("exports").join(format!("strength-coupons.{fmt}")));
    if let Some(parent) = out_path.parent()
        && !parent.as_os_str().is_empty()
        && let Err(e) = std::fs::create_dir_all(parent)
    {
        errln!("error: failed to create output dir: {e}");
        return 2;
    }

    let spec = StrengthCouponSpec::default();
    let res = match fmt.as_str() {
        "step" | "stp" => {
            let solids = parts_proof::build_strength_coupon_brep(&spec);
            parts_geom::export_brep_step(&solids, &out_path)
        }
        "3mf" | "stl" => {
            let mesh = parts_proof::build_strength_coupon_scene(&spec);
            export_mesh_to_path(&mesh, &fmt, &out_path)
        }
        other => Err(format!(
            "unsupported strength coupon format '{other}' (expected step|3mf|stl)"
        )),
    };
    if let Err(e) = res {
        errln!("error: {e}");
        return 2;
    }
    outln!(
        "Generated 3-point bend strength coupons (XY flat + Z upright, span {:.0}×{:.0}×{:.1} mm, {}) -> {}",
        spec.span_mm,
        spec.width_mm,
        spec.thickness_mm,
        fmt.to_ascii_uppercase(),
        out_path.display()
    );
    0
}

fn cmd_calibrate_strength_record(args: &[String]) -> i32 {
    let mut printer = "Bambu Lab P1S".to_string();
    let mut material = "PETG".to_string();
    let mut spool_id = "spool-01".to_string();
    let mut nozzle_mm = 0.4_f64;
    let mut layer_mm = 0.20_f64;
    let mut temp_c = 240.0_f64;
    let mut date = "2026-12-28".to_string();
    let mut xy_n: Option<f64> = None;
    let mut z_n: Option<f64> = None;
    let mut xy_def: Option<f64> = None;
    let mut z_def: Option<f64> = None;
    let mut out_path: Option<PathBuf> = None;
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
        let parse_pos = |flag_name: &str, v: &str| -> Result<f64, String> {
            match v.parse::<f64>() {
                Ok(n) if n.is_finite() && n > 0.0 => Ok(n),
                _ => Err(format!(
                    "invalid {flag_name} '{v}' (expected positive float)"
                )),
            }
        };

        match flag {
            "--printer" => match take_val("--printer", &mut i) {
                Ok(v) => printer = v,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--material" => match take_val("--material", &mut i) {
                Ok(v) => material = v,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--spool" => match take_val("--spool", &mut i) {
                Ok(v) => spool_id = v,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--nozzle" => {
                match take_val("--nozzle", &mut i).and_then(|v| parse_pos("--nozzle", &v)) {
                    Ok(v) => nozzle_mm = v,
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--layer" => match take_val("--layer", &mut i).and_then(|v| parse_pos("--layer", &v)) {
                Ok(v) => layer_mm = v,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--temp" => match take_val("--temp", &mut i).and_then(|v| parse_pos("--temp", &v)) {
                Ok(v) => temp_c = v,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--date" => match take_val("--date", &mut i) {
                Ok(v) => date = v,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--xy-n" => match take_val("--xy-n", &mut i).and_then(|v| parse_pos("--xy-n", &v)) {
                Ok(v) => xy_n = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--z-n" => match take_val("--z-n", &mut i).and_then(|v| parse_pos("--z-n", &v)) {
                Ok(v) => z_n = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--xy-def" => {
                match take_val("--xy-def", &mut i).and_then(|v| parse_pos("--xy-def", &v)) {
                    Ok(v) => xy_def = Some(v),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--z-def" => match take_val("--z-def", &mut i).and_then(|v| parse_pos("--z-def", &v)) {
                Ok(v) => z_def = Some(v),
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
            "--json" => {
                json = true;
                i += 1;
            }
            other => {
                errln!("error: unknown option '{other}' for calibrate strength record");
                return 2;
            }
        }
    }

    let (Some(xy_break_n), Some(z_break_n)) = (xy_n, z_n) else {
        errln!(
            "error: --xy-n <F> and --z-n <F> are required for `parts calibrate strength record`"
        );
        return 2;
    };

    let meas = SpoolStrengthMeasurement {
        printer,
        material,
        spool_id,
        nozzle_mm,
        layer_mm,
        temp_c,
        measured_date: date,
        xy_break_n,
        z_break_n,
        xy_deflection_mm: xy_def,
        z_deflection_mm: z_def,
        coupon: StrengthCouponSpec::default(),
    };
    let cal = match parts_proof::fit_spool_strength(&meas) {
        Ok(c) => c,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    if let Some(ref out_p) = out_path
        && let Err(e) = parts_proof::save_strength_calibration(&cal, out_p)
    {
        errln!("error: {e}");
        return 2;
    }

    if json {
        match serde_json::to_string_pretty(&cal) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "Fitted Spool Strength Calibration [{} · {} · {}]",
            cal.printer,
            cal.material,
            cal.spool_id
        );
        outln!(
            "  3-Pt Bend:  XY {:.1} N -> σ_xy = {:.2} MPa · Z {:.1} N -> σ_z = {:.2} MPa",
            cal.xy_break_n,
            cal.yield_xy_mpa,
            cal.z_break_n,
            cal.yield_z_mpa
        );
        outln!(
            "  Modulus:    E_xy = {:.0} MPa · E_z = {:.0} MPa · z/xy ratio = {:.3}",
            cal.e_xy_mpa,
            cal.e_z_mpa,
            cal.anisotropy_ratio_z_over_xy
        );
        for w in &cal.warnings {
            outln!("  Warning:    {w}");
        }
        if let Some(ref out_p) = out_path {
            outln!("  Saved:      {}", out_p.display());
        }
    }

    0
}
