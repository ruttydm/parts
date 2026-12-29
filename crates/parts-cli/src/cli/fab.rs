#![forbid(unsafe_code)]

//! CAD / manufacturing export CLI commands: `build`, `drawing`, `cam`, `unfold`, `urdf`.

use super::output::{self, errln, outln};
use super::{
    load_model_for_cli, parse_param_kv, parse_sheet_material, truncate_str, write_output_file,
};
use crate::multiphysics;
use crate::state::{
    compute_sheet_unfold_for_doc, export_ap242_for_doc, export_mesh_to_path, sheet_spec_for_doc,
    urdf_joints_for_doc,
};
use parts_fab::{DrawingOptions, DrawingPaperSize, ProjectionAngle, SheetMaterial};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

pub(super) fn cmd_build(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut format: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();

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
                    "usage: parts build <file> --format step|ap242|3mf|stl|dxf|cut-pdf|drawing|urdf|cam [--param k=v ...] [-o <out>]"
                );
                return 0;
            }
            "--format" | "-f" => {
                let Some(v) = args.get(i + 1) else {
                    errln!(
                        "error: --format requires step|ap242|3mf|stl|dxf|cut-pdf|drawing|urdf|cam"
                    );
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
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: -o requires an output path");
                    return 2;
                };
                out_path = Some(PathBuf::from(v));
                i += 2;
            }
            arg if arg.starts_with('-') => {
                errln!("error: unknown option '{arg}' for build");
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
            "usage: parts build <file> --format step|ap242|3mf|stl|dxf|cut-pdf|urdf [--param k=v ...] [-o <out>]"
        );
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
        .unwrap_or_else(|| "step".into());

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }

    match fmt.as_str() {
        "ap242" | "step-ap242" => {
            let out_p = out_path
                .unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-ap242.step")));
            if let Err(e) = export_ap242_for_doc(&doc, &mesh, &overrides, &out_p) {
                errln!("error: AP242 export failed: {e}");
                return 2;
            }
            outln!(
                "Built {} (AP242 · {:.1} g) -> {}",
                doc.title,
                mesh.total_mass_g,
                out_p.display()
            );
            0
        }
        "dxf" => {
            let out_p = out_path
                .unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-flat.dxf")));
            let rep = compute_sheet_unfold_for_doc(&doc, &mesh, &effective);
            if let Err(e) = parts_fab::write_flat_pattern_dxf(&rep, &out_p) {
                errln!("error: DXF export failed: {e}");
                return 2;
            }
            outln!(
                "Built {} (DXF R12 · {:.1}×{:.1} mm flat) -> {}",
                doc.title,
                rep.flat_width_mm,
                rep.flat_length_mm,
                out_p.display()
            );
            0
        }
        "cut-pdf" | "cut_pdf" | "pdf" => {
            let out_p = out_path
                .unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-cut-1to1.pdf")));
            let rep = compute_sheet_unfold_for_doc(&doc, &mesh, &effective);
            if let Err(e) = parts_fab::write_cut_template_pdf(&rep, &out_p) {
                errln!("error: 1:1 cut PDF export failed: {e}");
                return 2;
            }
            outln!(
                "Built {} (1:1 CUT PDF · {:.1}×{:.1} mm flat) -> {}",
                doc.title,
                rep.flat_width_mm,
                rep.flat_length_mm,
                out_p.display()
            );
            0
        }
        "drawing" | "drawing-pdf" | "blueprint" => {
            let out_p = out_path
                .unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-drawing.pdf")));
            let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
            let d_opts = DrawingOptions::default();
            match parts_fab::write_engineering_drawing_pdf(&out_p, &doc, &mesh, &fab, &d_opts) {
                Ok(rep) => {
                    let kb = (rep.pdf_bytes as f64 / 1024.0).max(0.1);
                    outln!(
                        "Built {} (DRAWING PDF · {} · {} vis/{} hid · {kb:.1} KB) -> {}",
                        doc.title,
                        rep.scale_label,
                        rep.visible_edges,
                        rep.hidden_edges,
                        out_p.display()
                    );
                    0
                }
                Err(e) => {
                    errln!("error: drawing PDF export failed: {e}");
                    2
                }
            }
        }
        "cam" | "nc" | "cnc" => {
            let bundle = multiphysics::run_cam_suite(&doc, &mesh, None);
            let post_slug = multiphysics::cam_post_label(bundle.program.post);
            let out_nc = out_path
                .unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-{post_slug}.nc")));
            if let Some(parent) = out_nc.parent()
                && !parent.as_os_str().is_empty()
                && let Err(e) = std::fs::create_dir_all(parent)
            {
                errln!("error: failed to create {}: {e}", parent.display());
                return 2;
            }
            if let Err(e) = parts_fab::write_cnc_gcode(&out_nc, &bundle.program) {
                errln!("error: CAM G-code export failed: {e}");
                return 2;
            }
            let setup_path = out_nc.with_extension("setup.md");
            if let Err(e) = std::fs::write(&setup_path, bundle.program.setup_sheet_md.as_bytes()) {
                errln!("error: failed to write setup sheet: {e}");
                return 2;
            }
            outln!(
                "Built {} (CAM {} · {} ops · {:.2} min · {:.2} cm³) -> {} (+ {})",
                doc.title,
                multiphysics::cam_post_display(bundle.program.post),
                bundle.program.operations.len(),
                bundle.program.total_time_min,
                bundle.program.total_removed_cm3,
                out_nc.display(),
                setup_path.display()
            );
            if bundle.passed { 0 } else { 1 }
        }
        "urdf" => {
            let out_dir =
                out_path.unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-urdf")));
            let joints = urdf_joints_for_doc(&doc, stem, &mesh);
            match parts_fab::write_urdf_bundle(&out_dir, stem, &mesh, &joints) {
                Ok(rep) => {
                    outln!(
                        "Built {} (URDF · {} links · {} joints · {:.3} kg) -> {}",
                        doc.title,
                        rep.validation.link_count,
                        rep.validation.joint_count,
                        rep.validation.total_mass_kg,
                        rep.urdf_path.display()
                    );
                    0
                }
                Err(e) => {
                    errln!("error: URDF export failed: {e}");
                    2
                }
            }
        }
        _ => {
            let out_p =
                out_path.unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}.{fmt}")));
            if let Err(e) = export_mesh_to_path(&mesh, &fmt, &out_p) {
                errln!("error: export failed: {e}");
                return 2;
            }
            outln!(
                "Built {} ({} · {:.1} g) -> {}",
                doc.title,
                fmt.to_ascii_uppercase(),
                mesh.total_mass_g,
                out_p.display()
            );
            0
        }
    }
}

pub(super) fn cmd_unfold(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut material_opt: Option<SheetMaterial> = None;
    let mut thickness_opt: Option<f64> = None;
    let mut k_opt: Option<f64> = None;
    let mut format: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;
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
                    "usage: parts unfold <file> [--material al5052|al6061|steel|ss304|brass|copper] [--thickness <mm>] [--k <factor>] [--format dxf|pdf|both] [--param k=v ...] [-o <path>] [--json]"
                );
                return 0;
            }
            "--material" => {
                match take_val("--material", &mut i).and_then(|v| parse_sheet_material(&v)) {
                    Ok(m) => material_opt = Some(m),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--thickness" => match take_val("--thickness", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(t) if t.is_finite() && t > 0.1 => thickness_opt = Some(t),
                    _ => {
                        errln!("error: invalid --thickness '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--k" => match take_val("--k", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(k) if k.is_finite() && (0.1..=0.9).contains(&k) => k_opt = Some(k),
                    _ => {
                        errln!("error: invalid --k '{v}' (expected 0.1..0.9)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--format" | "-f" => match take_val("--format", &mut i) {
                Ok(v) => {
                    let low = v.to_ascii_lowercase();
                    if !matches!(low.as_str(), "dxf" | "pdf" | "both") {
                        errln!("error: unknown --format '{v}' (expected dxf|pdf|both)");
                        return 2;
                    }
                    format = Some(low);
                }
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
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for unfold");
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
            "usage: parts unfold <file> [--material al5052|al6061|steel|ss304|brass|copper] [--thickness <mm>] [--k <factor>] [--format dxf|pdf|both] [--param k=v ...] [-o <path>] [--json]"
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

    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }

    let mut spec = sheet_spec_for_doc(&doc, stem, &mesh, &effective);
    if let Some(m) = material_opt {
        spec.material = m;
    }
    if let Some(t) = thickness_opt {
        spec.thickness_mm = t;
    }
    if let Some(k) = k_opt {
        spec.k_factor_override = Some(k);
    }

    let report = parts_fab::unfold_sheet_metal(&spec);
    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
                .filter(|s| matches!(s.as_str(), "dxf" | "pdf"))
        })
        .unwrap_or_else(|| "both".into());

    let (dxf_path, pdf_path) = match fmt.as_str() {
        "dxf" => {
            let p = out_path
                .unwrap_or_else(|| std::env::temp_dir().join(format!("parts_unfold_{stem}.dxf")));
            if let Err(e) = parts_fab::write_flat_pattern_dxf(&report, &p) {
                errln!("error: failed to write DXF: {e}");
                return 2;
            }
            (Some(p), None)
        }
        "pdf" => {
            let p = out_path.unwrap_or_else(|| {
                std::env::temp_dir().join(format!("parts_unfold_{stem}_1to1.pdf"))
            });
            if let Err(e) = parts_fab::write_cut_template_pdf(&report, &p) {
                errln!("error: failed to write 1:1 PDF: {e}");
                return 2;
            }
            (None, Some(p))
        }
        _ => {
            let (dp, pp) = match out_path {
                Some(ref base) if base.is_dir() => (
                    base.join(format!("{stem}-flat.dxf")),
                    base.join(format!("{stem}-cut-1to1.pdf")),
                ),
                Some(ref base) => (base.with_extension("dxf"), base.with_extension("pdf")),
                None => (
                    std::env::temp_dir().join(format!("parts_unfold_{stem}.dxf")),
                    std::env::temp_dir().join(format!("parts_unfold_{stem}_1to1.pdf")),
                ),
            };
            if let Err(e) = parts_fab::write_flat_pattern_dxf(&report, &dp) {
                errln!("error: failed to write DXF: {e}");
                return 2;
            }
            if let Err(e) = parts_fab::write_cut_template_pdf(&report, &pp) {
                errln!("error: failed to write 1:1 PDF: {e}");
                return 2;
            }
            (Some(dp), Some(pp))
        }
    };

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "dfm_passed": report.dfm_passed,
            "material": report.material.name(),
            "thickness_mm": report.thickness_mm,
            "k_factor": report.k_factor,
            "flat_width_mm": report.flat_width_mm,
            "flat_length_mm": report.flat_length_mm,
            "flat_area_mm2": report.flat_area_mm2,
            "mass_g": report.mass_g,
            "bend_count": report.bend_lines.len(),
            "hole_count": report.holes.len(),
            "bend_lines": report.bend_lines,
            "holes": report.holes,
            "dfm_findings": report.findings,
            "dxf_path": dxf_path.as_ref().map(|p| p.display().to_string()),
            "pdf_path": pdf_path.as_ref().map(|p| p.display().to_string()),
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize unfold report: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "Sheet Unfold: {}  [{} · T={:.2} mm · K={:.2}]",
            doc.title,
            report.material.name(),
            report.thickness_mm,
            report.k_factor
        );
        outln!("{}", "-".repeat(88));
        outln!(
            "  DFM Status:   {}  ({} bends · {} holes · {:.1} g)",
            if report.dfm_passed { "PASS" } else { "FAIL" },
            report.bend_lines.len(),
            report.holes.len(),
            report.mass_g
        );
        outln!(
            "  Flat Blank:   {:.2} × {:.2} mm  ({:.1} mm²)",
            report.flat_width_mm,
            report.flat_length_mm,
            report.flat_area_mm2
        );
        for b in &report.bend_lines {
            outln!(
                "  Bend {:<14}: {} {:.0}° R{:.2} mm · BA={:.3} mm · BD={:.3} mm",
                b.flange_name,
                b.direction.as_str(),
                b.angle_deg,
                b.inner_radius_mm,
                b.bend_allowance_mm,
                b.bend_deduction_mm
            );
        }
        for f in &report.findings {
            outln!("  [{}] {}: {}", f.severity.as_str(), f.code, f.message);
        }
        if let Some(ref dp) = dxf_path {
            outln!("  DXF Output:   {}", dp.display());
        }
        if let Some(ref pp) = pdf_path {
            outln!("  1:1 PDF:      {}", pp.display());
        }
    }

    if report.dfm_passed { 0 } else { 1 }
}

pub(super) fn cmd_urdf(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut out_dir: Option<PathBuf> = None;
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
                outln!("usage: parts urdf <file> [--param k=v ...] [-o <dir>] [--json]");
                return 0;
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
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_dir = Some(PathBuf::from(v)),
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
                errln!("error: unknown option '{a}' for urdf");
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
        errln!("usage: parts urdf <file> [--param k=v ...] [-o <dir>] [--json]");
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");

    let out_dir =
        out_dir.unwrap_or_else(|| std::env::temp_dir().join(format!("parts_urdf_{stem}")));
    let joints = urdf_joints_for_doc(&doc, stem, &mesh);
    let bundle = match parts_fab::write_urdf_bundle(&out_dir, stem, &mesh, &joints) {
        Ok(b) => b,
        Err(e) => {
            errln!("error: URDF export failed: {e}");
            return 1;
        }
    };

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "valid": true,
            "out_dir": out_dir.display().to_string(),
            "urdf_path": bundle.urdf_path.display().to_string(),
            "assembly_3mf_path": bundle.assembly_3mf_path.display().to_string(),
            "mesh_stl_paths": bundle.mesh_stl_paths.iter().map(|p| p.display().to_string()).collect::<Vec<_>>(),
            "validation": bundle.validation,
            "joints": joints,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize URDF report: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "URDF Bundle: {}  [robot: {} · root: {}]",
            doc.title,
            bundle.validation.robot_name,
            bundle.validation.root_link
        );
        outln!(
            "  Links/Joints: {} links · {} joints (rev={}, cont={}, pris={}, fixed={})",
            bundle.validation.link_count,
            bundle.validation.joint_count,
            bundle.validation.revolute_joints,
            bundle.validation.continuous_joints,
            bundle.validation.prismatic_joints,
            bundle.validation.fixed_joints
        );
        outln!(
            "  Total Mass:   {:.4} kg ({:.1} g)",
            bundle.validation.total_mass_kg,
            bundle.validation.total_mass_kg * 1000.0
        );
        outln!("  URDF File:    {}", bundle.urdf_path.display());
        outln!(
            "  Link STLs:    {} files under {}/meshes/",
            bundle.mesh_stl_paths.len(),
            out_dir.display()
        );
    }

    0
}

pub(super) fn cmd_drawing(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut paper = DrawingPaperSize::A3Landscape;
    let mut projection = ProjectionAngle::ThirdAngle;
    let mut rev = "A".to_string();
    let mut include_hidden_lines = true;
    let mut overrides = BTreeMap::new();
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

        match flag {
            "-h" | "--help" => {
                outln!(
                    "usage: parts drawing <file> [--paper a3|a4] [--projection third|first] [--rev A] [--no-hidden] [--param k=v ...] [-o <sheet.pdf>] [--json]"
                );
                return 0;
            }
            "--paper" => match take_val("--paper", &mut i) {
                Ok(v) => match v.to_ascii_lowercase().as_str() {
                    "a3" | "a3-landscape" => paper = DrawingPaperSize::A3Landscape,
                    "a4" | "a4-landscape" => paper = DrawingPaperSize::A4Landscape,
                    other => {
                        errln!("error: unknown --paper '{other}' (expected a3|a4)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--projection" => match take_val("--projection", &mut i) {
                Ok(v) => match v.to_ascii_lowercase().as_str() {
                    "third" | "third-angle" | "asme" => projection = ProjectionAngle::ThirdAngle,
                    "first" | "first-angle" | "iso" => projection = ProjectionAngle::FirstAngle,
                    other => {
                        errln!("error: unknown --projection '{other}' (expected third|first)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--rev" => match take_val("--rev", &mut i) {
                Ok(v) => rev = v,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--no-hidden" => {
                include_hidden_lines = false;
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
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for drawing");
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
            "usage: parts drawing <file> [--paper a3|a4] [--projection third|first] [--rev A] [--no-hidden] [--param k=v ...] [-o <sheet.pdf>] [--json]"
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

    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");
    let out_p =
        out_path.unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-drawing.pdf")));
    let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
    let opts = DrawingOptions {
        paper,
        projection,
        revision: rev.clone(),
        include_hidden_lines,
        ..DrawingOptions::default()
    };

    let report = match parts_fab::write_engineering_drawing_pdf(&out_p, &doc, &mesh, &fab, &opts) {
        Ok(r) => r,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };
    let kb = (report.pdf_bytes as f64 / 1024.0).max(0.1);

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "out": out_p.display().to_string(),
            "paper": paper.code(),
            "projection": projection.label(),
            "revision": rev,
            "include_hidden_lines": include_hidden_lines,
            "scale_label": report.scale_label,
            "scale_ratio": report.scale_ratio,
            "visible_edges": report.visible_edges,
            "hidden_edges": report.hidden_edges,
            "outer_dims_mm": report.outer_dims_mm,
            "bore_callouts": report.bore_callouts,
            "datum_count": report.datum_count,
            "bom_rows": report.bom_rows,
            "pdf_bytes": report.pdf_bytes,
            "pdf_kb": (kb * 10.0).round() / 10.0,
            "report": report,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize drawing report: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "Engineering Shop Drawing: {} [{} · {} · Rev {} · Scale {}]",
            doc.title,
            paper.code(),
            projection.label(),
            rev,
            report.scale_label
        );
        outln!(
            "  Envelope:     {:.1} × {:.1} × {:.1} mm",
            report.outer_dims_mm[0],
            report.outer_dims_mm[1],
            report.outer_dims_mm[2]
        );
        outln!(
            "  HLR Edges:    {} visible · {} hidden",
            report.visible_edges,
            report.hidden_edges
        );
        outln!(
            "  Annotations:  {} bore callout(s) · {} datum(s) · {} BOM row(s)",
            report.bore_callouts.len(),
            report.datum_count,
            report.bom_rows
        );
        if !report.bore_callouts.is_empty() {
            outln!("  Bores:        {}", report.bore_callouts.join(" | "));
        }
        outln!("  Saved PDF:    {} ({kb:.1} KB)", out_p.display());
    }

    0
}

fn cam_op_kind_label(kind: parts_fab::CamOpKind) -> &'static str {
    match kind {
        parts_fab::CamOpKind::Facing => "Facing",
        parts_fab::CamOpKind::AdaptivePocket => "AdaptivePocket",
        parts_fab::CamOpKind::ContourFinish => "ContourFinish",
        parts_fab::CamOpKind::HelicalBore => "HelicalBore",
        parts_fab::CamOpKind::PeckDrill => "PeckDrill",
        parts_fab::CamOpKind::EdgeChamfer => "EdgeChamfer",
    }
}

pub(super) fn cmd_cam(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut post_override: Option<parts_fab::CncPostProcessor> = None;
    let mut step_frac: Option<f32> = None;
    let mut out_nc: Option<PathBuf> = None;
    let mut setup_sheet_path: Option<PathBuf> = None;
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
                    "usage: parts cam <file> [--post grbl|linuxcnc|haas|fanuc] [--step 0.0..1.0] [--out <file.nc>] [--setup-sheet <file.md>] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--post" => {
                match take_val("--post", &mut i).and_then(|v| multiphysics::parse_cnc_post(&v)) {
                    Ok(p) => post_override = Some(p),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--step" => match take_val("--step", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(s) if s.is_finite() => step_frac = Some(s.clamp(0.0, 1.0)),
                    _ => {
                        errln!("error: invalid --step '{v}' (expected 0.0..1.0)");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("--out", &mut i) {
                Ok(v) => out_nc = Some(PathBuf::from(v)),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--setup-sheet" => match take_val("--setup-sheet", &mut i) {
                Ok(v) => setup_sheet_path = Some(PathBuf::from(v)),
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
                errln!("error: unknown option '{a}' for cam");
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
            "usage: parts cam <file> [--post grbl|linuxcnc|haas|fanuc] [--step 0.0..1.0] [--out <file.nc>] [--setup-sheet <file.md>] [--json]"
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

    let bundle = multiphysics::run_cam_suite(&doc, &mesh, post_override);
    let prog = &bundle.program;
    let ver = &prog.verification;
    let phys = &bundle.milling_physics;

    let step_snapshot = step_frac.map(|f| {
        let g = parts_fab::simulate_dexel_stock(prog, f);
        serde_json::json!({
            "step": f,
            "removed_cm3": g.removed_volume_cm3(),
            "rest_material_cm3": g.rest_material_volume_cm3(),
            "max_gouge_mm": g.max_gouge_mm(),
            "clamp_collisions": g.clamp_collision_count,
        })
    });

    if let Some(ref p) = out_nc {
        if let Some(parent) = p.parent()
            && !parent.as_os_str().is_empty()
            && let Err(e) = std::fs::create_dir_all(parent)
        {
            errln!("error: failed to create {}: {e}", parent.display());
            return 2;
        }
        if let Err(e) = parts_fab::write_cnc_gcode(p, prog) {
            errln!("error: failed to write G-code: {e}");
            return 2;
        }
    }
    if let Some(ref sp) = setup_sheet_path
        && let Err(e) = write_output_file(sp, prog.setup_sheet_md.as_bytes())
    {
        errln!("error: {e}");
        return 2;
    }

    let passed = ver.gouge_free && ver.clamp_clear && !prog.operations.is_empty();

    if json {
        let ops_json: Vec<serde_json::Value> = prog
            .operations
            .iter()
            .map(|op| {
                serde_json::json!({
                    "index": op.index,
                    "name": op.name,
                    "kind": cam_op_kind_label(op.kind),
                    "tool_number": op.tool.number,
                    "tool_name": op.tool.name,
                    "tool_diameter_mm": op.tool.diameter_mm,
                    "rpm": op.rpm,
                    "feed_mm_min": op.feed_mm_min,
                    "mrr_cm3_min": op.mrr_cm3_min,
                    "spindle_power_kw": op.spindle_power_kw,
                    "tool_deflection_um": op.tool_deflection_um,
                    "est_time_sec": op.est_time_sec,
                    "move_count": op.moves.len(),
                })
            })
            .collect();

        let payload = serde_json::json!({
            "file": file,
            "title": prog.part_title,
            "post": multiphysics::cam_post_label(prog.post),
            "passed": passed,
            "gouge_free": ver.gouge_free,
            "max_gouge_mm": ver.max_gouge_mm,
            "clamp_clear": ver.clamp_clear,
            "clamp_collisions": ver.clamp_collisions,
            "max_deflection_um": ver.max_deflection_um,
            "peak_spindle_kw": ver.peak_spindle_kw,
            "total_time_min": prog.total_time_min,
            "total_removed_cm3": prog.total_removed_cm3,
            "rest_material_cm3": prog.dexel.rest_material_volume_cm3(),
            "stock_bounds_min": prog.stock_bounds_min,
            "stock_bounds_max": prog.stock_bounds_max,
            "operations": ops_json,
            "diagnostics": ver.diagnostics,
            "milling_physics": {
                "analyzed_operation": bundle.analyzed_operation,
                "chipload_mm": phys.chipload_mm,
                "effective_chipload_mm": phys.effective_chipload_mm,
                "mrr_cm3_min": phys.mrr_cm3_min,
                "tangential_force_n": phys.tangential_force_n,
                "radial_force_n": phys.radial_force_n,
                "spindle_power_kw": phys.spindle_power_kw,
                "spindle_torque_nm": phys.spindle_torque_nm,
                "endmill_deflection_um": phys.endmill_deflection_um,
                "thin_wall_deflection_um": phys.thin_wall_deflection_um,
                "critical_ap_lim_mm": phys.critical_ap_lim_mm,
                "chatter_margin": phys.chatter_margin,
                "chatter_risk": phys.chatter_risk,
                "recommended_rpm": phys.recommended_rpm,
                "diagnostic": phys.diagnostic,
            },
            "step_snapshot": step_snapshot,
            "gcode_lines": prog.gcode.lines().count(),
            "out": out_nc.as_ref().map(|p| p.display().to_string()),
            "setup_sheet": setup_sheet_path.as_ref().map(|p| p.display().to_string()),
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize CAM report: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "CNC CAM: {} [post: {}]",
            prog.part_title,
            multiphysics::cam_post_display(prog.post)
        );
        outln!(
            "{:<4} {:<15} {:<24} {:>6} {:>7} {:>7} {:>8} {:>7}",
            "OP",
            "KIND",
            "TOOL",
            "RPM",
            "FEED",
            "MRR",
            "DEFLECT",
            "TIME"
        );
        outln!("{}", "-".repeat(86));
        for op in &prog.operations {
            outln!(
                "{:<4} {:<15} {:<24} {:>6} {:>7.0} {:>7.2} {:>6.1}µm {:>6.1}s",
                op.index + 1,
                cam_op_kind_label(op.kind),
                truncate_str(&format!("T{} {}", op.tool.number, op.tool.name), 24),
                op.rpm,
                op.feed_mm_min,
                op.mrr_cm3_min,
                op.tool_deflection_um,
                op.est_time_sec,
            );
        }
        outln!(
            "\nTotal: {:.2} min · Removed: {:.2} cm³ · Max deflection: {:.1} µm · Peak power: {:.3} kW",
            prog.total_time_min,
            prog.total_removed_cm3,
            ver.max_deflection_um.max(phys.endmill_deflection_um),
            ver.peak_spindle_kw
        );
        outln!(
            "Chatter ({}): margin {:.2}× (ap_lim {:.2} mm, endmill {:.1} µm, wall {:.1} µm) {}",
            bundle.analyzed_operation,
            phys.chatter_margin,
            phys.critical_ap_lim_mm,
            phys.endmill_deflection_um,
            phys.thin_wall_deflection_um,
            phys.diagnostic.as_deref().unwrap_or("STABLE")
        );
        let gouge_tag = if ver.gouge_free {
            "PASS (0.000 mm)".to_string()
        } else {
            format!("#GOUGE! ({:.3} mm)", ver.max_gouge_mm)
        };
        let clamp_tag = if ver.clamp_clear {
            "PASS (0 collisions)".to_string()
        } else {
            format!("#CLAMP! ({} collisions)", ver.clamp_collisions)
        };
        outln!("Verification: Gouge {gouge_tag} · Clamp {clamp_tag}");
        if let Some(ref p) = out_nc {
            outln!(
                "G-code: {} ({} lines)",
                p.display(),
                prog.gcode.lines().count()
            );
        }
        if let Some(ref sp) = setup_sheet_path {
            outln!("Setup sheet: {}", sp.display());
        }
    }

    if passed { 0 } else { 1 }
}
