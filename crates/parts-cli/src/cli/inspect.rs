#![forbid(unsafe_code)]

//! Inspection & analysis CLI commands: `inspect`, `measure`, `diff`, `notes`, `board`, `harness`, `decompile`.

use super::output::{self, errln, out, outln};
use super::{
    caliper_kind_str, caliper_measurement_json, format_surface_kind, load_git_head_mesh,
    load_model_for_cli, load_model_for_cli_at, parse_param_kv, resolve_model_disk_path,
    truncate_str, write_output_file,
};
use crate::multiphysics;
use crate::theme::ThemePreset;
use parts_geom::{BoreDrift, StepFeatureReport};
use parts_lang::ModelKind;
use parts_view::{HeadlessRenderOpts, RenderMode, ViewPreset};
use serde::Serialize;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

#[derive(Serialize)]
struct InspectSummary<'a> {
    name: &'a str,
    title: &'a str,
    watertight: bool,
    total_mass_g: f32,
    bounds_mm: [f32; 3],
    part_count: usize,
    face_count: usize,
    faces: &'a [parts_geom::FaceMeta],
    #[serde(skip_serializing_if = "Option::is_none")]
    recognized_features: Option<StepFeatureReport>,
}

pub(super) fn cmd_inspect(args: &[String]) -> i32 {
    let mut positional = Vec::new();
    let mut json = output::has_json_flag(args);
    let mut features = false;
    let mut overrides = BTreeMap::new();

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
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
        match raw_arg {
            "-h" | "--help" => {
                outln!(
                    "usage: parts inspect <file> [face] [--features] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "--features" => {
                features = true;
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
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for inspect");
                return 2;
            }
            p => {
                positional.push(p.to_string());
                i += 1;
            }
        }
    }

    let Some(file) = positional.first() else {
        errln!("usage: parts inspect <file> [face] [--features] [--json]");
        return 2;
    };
    let face_query = positional.get(1);

    let (doc, mesh, _) = match load_model_for_cli(file, &overrides) {
        Ok(x) => x,
        Err(e) => return output::emit_load_error(json, file, &e),
    };

    let is_external_step = matches!(&doc.model_kind, ModelKind::External(p)
        if p.extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp")));
    let recognized_features =
        (features || is_external_step).then(|| parts_geom::inspect_step_features(&mesh));

    if let Some(query) = face_query {
        let found = mesh
            .face_by_path(query)
            .or_else(|| mesh.faces.iter().find(|f| f.path.contains(query.as_str())));
        let Some(face) = found else {
            let candidates: Vec<&str> = mesh.faces.iter().map(|f| f.path.as_str()).collect();
            let suggestions = output::suggest_closest(query, &candidates, 4);
            let next_actions = vec![format!(
                "parts inspect {} --json",
                output::shell_quote_arg(file)
            )];
            return output::emit_cli_error_with_code(
                json,
                "#REF!",
                &format!("face '{query}' not found in {}", doc.title),
                None,
                &suggestions,
                &next_actions,
                1,
            );
        };
        if json {
            match serde_json::to_string_pretty(face) {
                Ok(s) => outln!("{s}"),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            }
        } else {
            outln!("Face:      {}", face.path);
            outln!("Face ID:   {}", face.face_id);
            outln!("Part:      {}", face.part_name);
            outln!("Surface:   {}", format_surface_kind(face.kind));
            outln!("Area:      {:.2} mm²", face.area_mm2);
            outln!("Overhang:  {:.1}°", face.overhang_deg);
            outln!(
                "Centroid:  ({:.2}, {:.2}, {:.2}) mm",
                face.centroid.x,
                face.centroid.y,
                face.centroid.z
            );
            outln!(
                "Normal:    ({:.3}, {:.3}, {:.3})",
                face.normal.x,
                face.normal.y,
                face.normal.z
            );
            if let Some(w) = face.min_wall_mm {
                outln!("Min Wall:  {w:.2} mm");
            }
        }
        return 0;
    }

    let sz = mesh.bounds.size();
    if json {
        let summary = InspectSummary {
            name: &mesh.name,
            title: &doc.title,
            watertight: mesh.watertight,
            total_mass_g: mesh.total_mass_g,
            bounds_mm: [sz.x, sz.y, sz.z],
            part_count: mesh.parts.len(),
            face_count: mesh.faces.len(),
            faces: &mesh.faces,
            recognized_features,
        };
        match serde_json::to_string_pretty(&summary) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "{}  ({:.1} × {:.1} × {:.1} mm · {:.1} g · {} parts · {} faces)",
            doc.title,
            sz.x,
            sz.y,
            sz.z,
            mesh.total_mass_g,
            mesh.parts.len(),
            mesh.faces.len()
        );
        outln!(
            "{:<24} {:<16} {:<18} {:>10} {:>9}",
            "FACE",
            "PART",
            "SURFACE",
            "AREA",
            "OVERHANG"
        );
        outln!("{}", "-".repeat(82));
        for f in &mesh.faces {
            outln!(
                "{:<24} {:<16} {:<18} {:>7.1} mm² {:>7.1}°",
                truncate_str(&f.path, 24),
                truncate_str(&f.part_name, 16),
                truncate_str(&format_surface_kind(f.kind), 18),
                f.area_mm2,
                f.overhang_deg
            );
        }
        if let Some(ref feat) = recognized_features {
            outln!(
                "\nRecognized Features ({} total · {} bores · {} counterbores · {} bosses · {} datums · {} pockets):",
                feat.features.len(),
                feat.bores,
                feat.counterbores,
                feat.bosses,
                feat.datums,
                feat.pockets
            );
            for rf in &feat.features {
                let mut detail = Vec::new();
                if let Some(d) = rf.diameter_mm {
                    detail.push(format!("Ø{d:.2} mm"));
                }
                if let Some(cb) = rf.counterbore_diameter_mm {
                    detail.push(format!("CB Ø{cb:.2} mm"));
                }
                if let Some(depth) = rf.depth_mm {
                    detail.push(format!("depth {depth:.1} mm"));
                }
                if let Some(ref hint) = rf.metric_thread_hint {
                    detail.push(hint.clone());
                }
                outln!(
                    "  {:<13} {:<26} {}",
                    format!("{:?}", rf.kind),
                    rf.path,
                    detail.join(" · ")
                );
            }
        }
    }
    0
}

#[derive(Serialize)]
struct DiffCliJson<'a> {
    file: &'a str,
    baseline: &'a str,
    volumetric_iou: f32,
    volumetric_iou_pct: f32,
    volume_delta_mm3: f32,
    bbox_delta_mm: [f32; 3],
    added_faces: &'a [String],
    removed_faces: &'a [String],
    shifted_faces: &'a [String],
    bore_drifts: &'a [BoreDrift],
    out: Option<String>,
}

pub(super) fn cmd_diff(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut against: Option<String> = None;
    let mut overrides = BTreeMap::new();
    let mut theme = ThemePreset::Graphite;
    let mut width: u32 = 1280;
    let mut height: u32 = 840;
    let mut quad = false;
    let mut preset = ViewPreset::Iso;
    let mut json = output::has_json_flag(args);
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--against=") {
            against = Some(val.to_string());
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
        if let Some(val) = arg.strip_prefix("--theme=") {
            let Some(p) = ThemePreset::from_str_name(val) else {
                errln!("error: unknown theme '{val}'");
                return 2;
            };
            theme = p;
            i += 1;
            continue;
        }
        if let Some(val) = arg.strip_prefix("--out=") {
            out_path = Some(PathBuf::from(val));
            i += 1;
            continue;
        }

        match arg {
            "-h" | "--help" => {
                outln!(
                    "usage: parts diff <file> [--against <baseline|HEAD>] [--param k=v ...] [--theme <preset>] [--width <px>] [--height <px>] [--json] [-o <diff.png>]"
                );
                return 0;
            }
            "--against" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --against requires a baseline path or HEAD");
                    return 2;
                };
                against = Some(v.clone());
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
            "--views" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --views requires quad|iso|front|right|top");
                    return 2;
                };
                match v.to_ascii_lowercase().as_str() {
                    "quad" => quad = true,
                    "iso" => {
                        quad = false;
                        preset = ViewPreset::Iso;
                    }
                    "front" => {
                        quad = false;
                        preset = ViewPreset::Front;
                    }
                    "right" => {
                        quad = false;
                        preset = ViewPreset::Right;
                    }
                    "top" => {
                        quad = false;
                        preset = ViewPreset::Top;
                    }
                    other => {
                        errln!("error: unknown --views '{other}'");
                        return 2;
                    }
                }
                i += 2;
            }
            "--theme" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --theme requires a value");
                    return 2;
                };
                let Some(p) = ThemePreset::from_str_name(v) else {
                    errln!("error: unknown theme '{v}'");
                    return 2;
                };
                theme = p;
                i += 2;
            }
            "--width" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    errln!("error: --width requires an integer");
                    return 2;
                };
                width = v.clamp(128, 4096);
                i += 2;
            }
            "--height" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    errln!("error: --height requires an integer");
                    return 2;
                };
                height = v.clamp(128, 4096);
                i += 2;
            }
            "--json" => {
                json = true;
                i += 1;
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
                errln!("error: unknown option '{a}' for diff");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else if against.is_none() {
                    // Allow convenient two-positional syntax: `parts diff v2.step v1.step`
                    against = Some(pos.to_string());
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
            "usage: parts diff <file> [--against <baseline|HEAD>] [--param k=v ...] [--json] [-o <diff.png>]"
        );
        return 2;
    };

    let (_, current_mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let (baseline_label, baseline_mesh) = match against.as_deref() {
        Some(target) if target.eq_ignore_ascii_case("HEAD") => {
            let Some(disk_path) = resolve_model_disk_path(&file) else {
                errln!("error: --against HEAD requires a file on disk (could not find '{file}')");
                return 2;
            };
            match load_git_head_mesh(&disk_path) {
                Ok(pair) => pair,
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            }
        }
        Some(other_path) => match load_model_for_cli(other_path, &BTreeMap::new()) {
            Ok((_, mesh, _)) => (other_path.to_string(), mesh),
            Err(e) => {
                errln!("error: failed to load baseline '{other_path}': {e}");
                return 2;
            }
        },
        None if !overrides.is_empty() => match load_model_for_cli(&file, &BTreeMap::new()) {
            Ok((_, mesh, _)) => (format!("{file} (defaults)"), mesh),
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        },
        None => {
            if let Some(disk_path) = resolve_model_disk_path(&file)
                && let Ok(pair) = load_git_head_mesh(&disk_path)
            {
                pair
            } else {
                match load_model_for_cli(&file, &BTreeMap::new()) {
                    Ok((_, mesh, _)) => (format!("{file} (defaults)"), mesh),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
        }
    };

    let report = parts_geom::compute_spatial_diff(&current_mesh, &baseline_mesh);

    let mut rendered_info: Option<(String, usize)> = None;
    if let Some(ref png_path) = out_path {
        let pal = theme.resolve();
        let (bg, grid, edge, accent) = pal.to_viewport_colors();
        let opts = HeadlessRenderOpts {
            width,
            height,
            quad,
            preset,
            mode: RenderMode::SpatialDiff,
            bg_color: bg,
            grid_color: grid,
            edge_color: edge,
            accent_color: accent,
            ..HeadlessRenderOpts::default()
        };
        let png = match parts_view::render_mesh_png(&report.diff_mesh, &opts) {
            Ok(b) => b,
            Err(e) => {
                errln!("error: diff render failed: {e}");
                return 2;
            }
        };
        if let Err(e) = write_output_file(png_path, &png) {
            errln!("error: {e}");
            return 2;
        }
        rendered_info = Some((png_path.display().to_string(), png.len()));
    }

    if json {
        let payload = DiffCliJson {
            file: &file,
            baseline: &baseline_label,
            volumetric_iou: report.volumetric_iou,
            volumetric_iou_pct: report.volumetric_iou * 100.0,
            volume_delta_mm3: report.volume_delta_mm3,
            bbox_delta_mm: report.bbox_delta_mm,
            added_faces: &report.added_faces,
            removed_faces: &report.removed_faces,
            shifted_faces: &report.shifted_faces,
            bore_drifts: &report.bore_drifts,
            out: rendered_info.as_ref().map(|(p, _)| p.clone()),
        };
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize diff report: {e}");
                return 2;
            }
        }
    } else {
        outln!("Spatial Diff: {file}  vs  {baseline_label}");
        outln!("{}", "-".repeat(72));
        outln!("Volumetric IoU:  {:.1}%", report.volumetric_iou * 100.0);
        outln!("Volume Delta:    {:+.2} mm³", report.volume_delta_mm3);
        outln!(
            "BBox Delta:      ΔX {:+.2} mm · ΔY {:+.2} mm · ΔZ {:+.2} mm",
            report.bbox_delta_mm[0],
            report.bbox_delta_mm[1],
            report.bbox_delta_mm[2]
        );
        if !report.bore_drifts.is_empty() {
            outln!("\nBore Drifts ({}):", report.bore_drifts.len());
            for bd in &report.bore_drifts {
                let d_delta = bd.new_diameter_mm - bd.old_diameter_mm;
                outln!(
                    "  {:<26} Ø{:.2} -> Ø{:.2} mm ({:+.2} mm) · center shift {:.2} mm",
                    bd.face_path,
                    bd.old_diameter_mm,
                    bd.new_diameter_mm,
                    d_delta,
                    bd.center_shift_mm
                );
            }
        }
        outln!(
            "\nAdded ({}):   {}",
            report.added_faces.len(),
            format_face_list(&report.added_faces)
        );
        outln!(
            "Removed ({}): {}",
            report.removed_faces.len(),
            format_face_list(&report.removed_faces)
        );
        outln!(
            "Shifted ({}): {}",
            report.shifted_faces.len(),
            format_face_list(&report.shifted_faces)
        );
        if let Some((path_str, bytes)) = rendered_info {
            outln!("\nRendered diff PNG: {path_str} ({width}×{height}, {bytes} bytes)");
        }
    }

    0
}

fn format_face_list(faces: &[String]) -> String {
    if faces.is_empty() {
        "none".into()
    } else {
        faces.join(", ")
    }
}

pub(super) fn cmd_notes(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut json = output::has_json_flag(args);

    for arg in args {
        match arg.as_str() {
            "--json" => json = true,
            a if a.starts_with('-') => {
                errln!("error: unknown option '{a}' for notes");
                return 2;
            }
            p => {
                if file.is_none() {
                    file = Some(p.to_string());
                } else {
                    errln!("error: unexpected argument '{p}'");
                    return 2;
                }
            }
        }
    }

    let Some(file) = file else {
        errln!("usage: parts notes <file> [--json]");
        return 2;
    };

    let (doc, _, sidecar) = match load_model_for_cli(&file, &BTreeMap::new()) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    if json {
        match serde_json::to_string_pretty(&sidecar.pins) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        }
    } else if sidecar.pins.is_empty() {
        outln!("{}: no review pins in .view.toml", doc.title);
    } else {
        outln!("{} — {} review pin(s):", doc.title, sidecar.pins.len());
        for pin in &sidecar.pins {
            let st = if pin.resolved { "resolved" } else { "open" };
            outln!(
                "  #{} [{}] @{} ({}): {}",
                pin.id,
                st,
                pin.face,
                pin.author,
                pin.text
            );
        }
    }
    0
}

pub(super) fn cmd_measure(args: &[String]) -> i32 {
    let mut positional: Vec<String> = Vec::new();
    let mut overrides = BTreeMap::new();
    let mut quad = false;
    let mut preset = ViewPreset::Iso;
    let mut theme = ThemePreset::Graphite;
    let mut width: u32 = 1280;
    let mut height: u32 = 840;
    let mut latch_deg: f32 = 0.0;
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
                    "usage: parts measure <file> <face_a> <face_b> [--param k=v ...] [--views iso|quad|front|right|top] [--theme <preset>] [-o <measure.png>] [--json]"
                );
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
            "--views" => match take_val("--views", &mut i) {
                Ok(v) => match v.to_ascii_lowercase().as_str() {
                    "quad" => quad = true,
                    "iso" => {
                        quad = false;
                        preset = ViewPreset::Iso;
                    }
                    "front" => {
                        quad = false;
                        preset = ViewPreset::Front;
                    }
                    "right" => {
                        quad = false;
                        preset = ViewPreset::Right;
                    }
                    "top" => {
                        quad = false;
                        preset = ViewPreset::Top;
                    }
                    other => {
                        errln!("error: unknown --views '{other}'");
                        return 2;
                    }
                },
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
                Ok(v) => match v.parse::<u32>() {
                    Ok(n) => width = n.clamp(128, 4096),
                    Err(_) => {
                        errln!("error: --width requires an integer");
                        return 2;
                    }
                },
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--height" => match take_val("--height", &mut i) {
                Ok(v) => match v.parse::<u32>() {
                    Ok(n) => height = n.clamp(128, 4096),
                    Err(_) => {
                        errln!("error: --height requires an integer");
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
                    Ok(d) if d.is_finite() => latch_deg = d.clamp(0.0, 115.0),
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
                errln!("error: unknown option '{a}' for measure");
                return 2;
            }
            pos => {
                positional.push(pos.to_string());
                i += 1;
            }
        }
    }

    if positional.len() < 3 {
        errln!(
            "usage: parts measure <file> <face_a> <face_b> [--param k=v ...] [--views iso|quad|front|right|top] [--theme <preset>] [-o <measure.png>] [--json]"
        );
        return 2;
    }
    let file = &positional[0];
    let face_a = &positional[1];
    let face_b = &positional[2];

    let (doc, mesh, _) = match load_model_for_cli_at(file, &overrides, latch_deg) {
        Ok(x) => x,
        Err(e) => return output::emit_load_error(json, file, &e),
    };

    let m = match parts_view::measure_face_paths(&mesh, face_a, face_b) {
        Ok(m) => m,
        Err(e) => {
            let candidates: Vec<&str> = mesh.faces.iter().map(|f| f.path.as_str()).collect();
            let bad = if mesh.face_by_path(face_a).is_none() {
                face_a
            } else {
                face_b
            };
            let suggestions = output::suggest_closest(bad, &candidates, 4);
            let next_actions = vec![format!(
                "parts inspect {} --json",
                output::shell_quote_arg(file)
            )];
            return output::emit_cli_error_with_code(
                json,
                "#REF!",
                &format!("#REF! {e}"),
                None,
                &suggestions,
                &next_actions,
                1,
            );
        }
    };

    let (rendered_out, rendered_bytes) = if let Some(ref out_p) = out_path {
        let pal = theme.resolve();
        let (bg, grid, edge, accent) = pal.to_viewport_colors();
        let opts = HeadlessRenderOpts {
            width,
            height,
            quad,
            preset,
            bg_color: bg,
            grid_color: grid,
            edge_color: edge,
            accent_color: accent,
            ..HeadlessRenderOpts::default()
        }
        .with_caliper(m.clone());
        let png = match parts_view::render_mesh_png(&mesh, &opts) {
            Ok(b) => b,
            Err(e) => {
                errln!("error: caliper render failed: {e}");
                return 2;
            }
        };
        if let Err(e) = write_output_file(out_p, &png) {
            errln!("error: {e}");
            return 2;
        }
        (Some(out_p.display().to_string()), Some(png.len()))
    } else {
        (None, None)
    };

    if json {
        let mut payload = caliper_measurement_json(&m);
        if let Some(obj) = payload.as_object_mut() {
            obj.insert("file".into(), serde_json::json!(file));
            obj.insert("title".into(), serde_json::json!(doc.title));
            obj.insert("out".into(), serde_json::json!(rendered_out));
            obj.insert("bytes".into(), serde_json::json!(rendered_bytes));
        }
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize measurement: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "3D Caliper: {} — {} ↔ {} [{}]",
            doc.title,
            m.face_a,
            m.face_b,
            caliper_kind_str(m.kind)
        );
        outln!(
            "  {:<18} {:.3} mm",
            format!("{}:", m.primary_label),
            m.primary_mm
        );
        if let Some(ang) = m.angle_deg {
            outln!("  Angle:             {ang:.2}°");
        }
        if let Some(coax) = m.coaxiality_mm {
            outln!("  Coaxiality:        {coax:.3} mm");
        }
        if let Some((da, db)) = m.bore_diameters_mm {
            outln!("  Bore Diameters:    Ø{da:.3} mm / Ø{db:.3} mm");
        }
        if let Some(wall) = m.wall_clearance_mm {
            outln!("  Wall Clearance:    {wall:.3} mm");
        }
        outln!("  Min Surface Gap:   {:.3} mm", m.min_surface_gap_mm);
        outln!(
            "  Delta XYZ:         ({:+.3}, {:+.3}, {:+.3}) mm",
            m.delta_xyz_mm[0],
            m.delta_xyz_mm[1],
            m.delta_xyz_mm[2]
        );
        outln!("  Agent Snippet:     {}", m.agent_snippet);
        if let (Some(out), Some(bytes)) = (rendered_out, rendered_bytes) {
            outln!("  Rendered PNG:      {out} ({width}×{height}, {bytes} bytes)");
        }
    }

    0
}

// ============================================================================
// v3.0.0 CLI Subcommands: cam, solve, decompile, board, harness
// ============================================================================

pub(super) fn cmd_decompile(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut opts = parts_lang::DecompileOptions::default();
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
                    "usage: parts decompile <file.step> [-o <out.parts>] [--title \"...\"] [--material \"...\"] [--printer \"...\"] [--json]"
                );
                return 0;
            }
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--title" => match take_val("--title", &mut i) {
                Ok(v) => opts.title = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--material" => match take_val("--material", &mut i) {
                Ok(v) => opts.material = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--printer" => match take_val("--printer", &mut i) {
                Ok(v) => opts.printer = Some(v),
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
                errln!("error: unknown option '{a}' for decompile");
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
            "usage: parts decompile <file.step> [-o <out.parts>] [--title \"...\"] [--material \"...\"] [--json]"
        );
        return 2;
    };
    let step_path = Path::new(&file);
    if !step_path.is_file() {
        errln!("error: STEP file not found: {file}");
        return 2;
    }

    let report = match parts_lang::decompile_step_file(step_path, &opts) {
        Ok(r) => r,
        Err(e) => {
            errln!("error: decompile failed: {e}");
            return if e.starts_with('#') { 1 } else { 2 };
        }
    };

    // Re-parse generated `.parts` source to extract exact recognized parameter & feature counts
    let parsed = parts_lang::parse_parts(&report.source, None);
    let verified_compile = parsed.is_ok();
    let param_count = parsed.as_ref().map_or(0, |d| d.params.len());
    let sz = report.bounds.size();

    let step_features = parts_geom::load_external_cad(step_path)
        .ok()
        .map(|m| parts_geom::inspect_step_features(&m));
    let bores = step_features.as_ref().map_or(0, |f| f.bores);
    let bosses = step_features.as_ref().map_or(0, |f| f.bosses);
    let pockets = step_features.as_ref().map_or(0, |f| f.pockets);

    if let Some(ref p) = out_path
        && let Err(e) = write_output_file(p, report.source.as_bytes())
    {
        errln!("error: {e}");
        return 2;
    }

    if json {
        let payload = serde_json::json!({
            "file": file,
            "out": out_path.as_ref().map(|p| p.display().to_string()),
            "verified_compile": verified_compile,
            "envelope_mm": [sz.x, sz.y, sz.z],
            "recognized_features": report.recognized_features,
            "bores": bores,
            "bosses": bosses,
            "pockets": pockets,
            "param_count": param_count,
            "warnings": report.warnings,
            "source": report.source,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize decompile report: {e}");
                return 2;
            }
        }
    } else if let Some(ref p) = out_path {
        outln!(
            "Decompiled {} -> {} ({:.1}×{:.1}×{:.1} mm · {} features: {} bores, {} bosses, {} pockets · {} params · verified={})",
            file,
            p.display(),
            sz.x,
            sz.y,
            sz.z,
            report.recognized_features,
            bores,
            bosses,
            pockets,
            param_count,
            verified_compile
        );
    } else {
        out!("{}", report.source);
    }

    if verified_compile { 0 } else { 1 }
}

pub(super) fn cmd_board(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut min_creepage_mm: f32 = 2.5;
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
                outln!("usage: parts board <file> [--min-creepage 2.5] [--json]");
                return 0;
            }
            "--min-creepage" => match take_val("--min-creepage", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(mm) if mm.is_finite() && mm > 0.0 => min_creepage_mm = mm,
                    _ => {
                        errln!("error: invalid --min-creepage '{v}'");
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
                errln!("error: unknown option '{a}' for board");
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
        errln!("usage: parts board <file> [--min-creepage 2.5] [--json]");
        return 2;
    };

    let is_raw_pcb = Path::new(&file)
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("kicad_pcb"));

    let report = if is_raw_pcb {
        match multiphysics::inspect_boards_from_doc_or_pcb(&file, None, min_creepage_mm) {
            Ok(r) => r,
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        }
    } else {
        let (doc, _, _) = match load_model_for_cli(&file, &BTreeMap::new()) {
            Ok(x) => x,
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        };
        let base_dir = doc.source_path.as_deref().and_then(Path::parent);
        match multiphysics::inspect_boards_from_doc_or_pcb(
            &file,
            Some((&doc, base_dir)),
            min_creepage_mm,
        ) {
            Ok(r) => r,
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        }
    };

    if json {
        match serde_json::to_string_pretty(&report) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize board report: {e}");
                return 2;
            }
        }
    } else {
        for b in &report.boards {
            outln!(
                "ECAD Board: {} ({}) — {:.1}×{:.1}×{:.2} mm (KiCad {})",
                b.alias,
                b.source,
                b.width_mm,
                b.height_mm,
                b.thickness_mm,
                b.version
            );
            outln!(
                "  Mounting holes: {} · Components: {} · Pads: {}",
                b.mounting_hole_count,
                b.component_count,
                b.pad_count
            );
            if !b.ports.is_empty() {
                outln!("  External ports ({}):", b.ports.len());
                for port in &b.ports {
                    outln!(
                        "    {} ({:?}) — cutout {:.1}×{:.1} mm, plug depth {:.1} mm",
                        port.refdes,
                        port.port_kind,
                        port.cutout_width_mm,
                        port.cutout_height_mm,
                        port.plug_clearance_depth_mm
                    );
                }
            }
            if !b.thermal_sources.is_empty() {
                outln!("  Thermal ICs ({}):", b.thermal_sources.len());
                for ts in &b.thermal_sources {
                    outln!(
                        "    {} ({}) — {:.2} W ({:.1} mm²)",
                        ts.refdes,
                        ts.value,
                        ts.power_watts,
                        ts.footprint_area_mm2
                    );
                }
            }
            let creep_status = if b.creepage.passed {
                format!(
                    "PASS (min {:.2} mm >= {:.2} mm, {} pairs)",
                    b.creepage.min_measured_mm,
                    b.creepage.min_required_mm,
                    b.creepage.checked_pairs
                )
            } else {
                format!(
                    "#CREEPAGE! FAIL (min {:.2} mm < {:.2} mm, {} violation(s))",
                    b.creepage.min_measured_mm,
                    b.creepage.min_required_mm,
                    b.creepage.violations.len()
                )
            };
            outln!("  Creepage: {creep_status}");
        }
    }

    if report.passed { 0 } else { 1 }
}

pub(super) fn cmd_harness(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut cut_list_path: Option<PathBuf> = None;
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
                    "usage: parts harness <file> [--cut-list <file.csv>] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--cut-list" => match take_val("--cut-list", &mut i) {
                Ok(v) => cut_list_path = Some(PathBuf::from(v)),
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
                errln!("error: unknown option '{a}' for harness");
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
        errln!("usage: parts harness <file> [--cut-list <file.csv>] [--param k=v ...] [--json]");
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    let Some(report) = parts_lang::evaluate_doc_harness(&doc, &mesh) else {
        errln!("error: no `route wire` declarations found in '{file}'");
        return 2;
    };

    if let Some(ref csv_path) = cut_list_path {
        let csv = multiphysics::harness_cut_list_csv(&report);
        if let Err(e) = write_output_file(csv_path, csv.as_bytes()) {
            errln!("error: {e}");
            return 2;
        }
    }

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "all_ok": report.all_ok,
            "wire_count": report.wires.len(),
            "total_length_mm": report.total_length_mm,
            "total_mass_g": report.total_mass_g,
            "total_cost_eur": report.total_cost_eur,
            "cut_list": cut_list_path.as_ref().map(|p| p.display().to_string()),
            "wires": report.wires.iter().map(|w| serde_json::json!({
                "name": w.spec.name,
                "from": w.spec.from_label,
                "to": w.spec.to_label,
                "awg": w.spec.awg,
                "waypoint_count": w.waypoints.len(),
                "cut_length_mm": w.cut_length_mm,
                "min_bend_limit_mm": w.spec.min_bend_radius_mm,
                "min_achieved_bend_radius_mm": w.min_achieved_bend_radius_mm,
                "bend_ok": w.bend_ok,
                "clearance_ok": w.clearance_ok,
                "min_obstacle_clearance_mm": w.min_obstacle_clearance_mm,
                "mass_g": w.mass_g,
                "est_cost_eur": w.est_cost_eur,
                "diagnostic": w.diagnostic,
            })).collect::<Vec<_>>(),
            "bom": report.bom,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => outln!("{s}"),
            Err(e) => {
                errln!("error: failed to serialize harness report: {e}");
                return 2;
            }
        }
    } else {
        outln!(
            "Wire Harness: {} ({} wire(s))",
            doc.title,
            report.wires.len()
        );
        outln!(
            "{:<14} {:<6} {:>4} {:>9} {:>14} {:>10} {:>7} STATUS",
            "WIRE",
            "AWG",
            "PTS",
            "CUT LEN",
            "BEND (MIN/LIM)",
            "CLEARANCE",
            "MASS"
        );
        outln!("{}", "-".repeat(84));
        for w in &report.wires {
            let status = if w.bend_ok && w.clearance_ok {
                "PASS"
            } else if !w.bend_ok {
                "#BEND!"
            } else {
                "#CLASH!"
            };
            outln!(
                "{:<14} {:<6} {:>4} {:>7.1}mm {:>6.1}/{:<5.1}mm {:>8.2}mm {:>5.2}g {}",
                truncate_str(&w.spec.name, 14),
                format!("{} AWG", w.spec.awg),
                w.waypoints.len(),
                w.cut_length_mm,
                w.min_achieved_bend_radius_mm,
                w.spec.min_bend_radius_mm,
                w.min_obstacle_clearance_mm,
                w.mass_g,
                status
            );
        }
        outln!(
            "\nTotal: {:.1} mm · {:.2} g · €{:.2} · {}",
            report.total_length_mm,
            report.total_mass_g,
            report.total_cost_eur,
            if report.all_ok { "PASS" } else { "FAIL" }
        );
        if let Some(ref csv_path) = cut_list_path {
            outln!("Cut-list CSV: {}", csv_path.display());
        }
    }

    if report.all_ok { 0 } else { 1 }
}
