#![forbid(unsafe_code)]

//! Headless rendering (`render`), full-window Studio snapshots (`snap`), and desktop launch.

use super::HELP_TEXT;
use super::output::{errln, out, outln};
use super::{
    OrientationArg, load_model_for_cli_at, parse_param_kv, parse_print_orientation,
    parse_seam_style, parse_section_axis, parse_support_style, write_output_file,
};
use crate::multiphysics;
use crate::state::{AppState, Tab, V6Preview, continuum, lifecycle};
use crate::theme::ThemePreset;
use crate::ui;
use parts_fab::{SeamStyle, SupportStyle};
use parts_sim::{FeaConfig, FilamentKind, MfgFilter, PrintOrientation};
use parts_view::{CadCompositor, HeadlessRenderOpts, RenderMode, SectionAxis, ViewPreset};
use rune::compose::{Compositor, Frame};
use rune::render::{Gpu, OFFSCREEN_FORMAT, Offscreen, Renderer};
use rune::{AppSpec, Env, Runtime, Tx};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

#[derive(Debug, Clone)]
pub struct SnapOpts {
    pub hand_demo: bool,
    pub file: Option<String>,
    pub tab: Tab,
    pub theme: ThemePreset,
    pub mode: RenderMode,
    pub section: SectionAxis,
    pub section_frac: f32,
    pub explode: f32,
    pub latch_angle_deg: Option<f32>,
    pub support_style: Option<SupportStyle>,
    pub seam_style: Option<SeamStyle>,
    pub reinforce_fea: bool,
    pub guide_step: Option<usize>,
    pub params: BTreeMap<String, f32>,
    pub select_face: Option<String>,
    pub measure_faces: Option<(String, String)>,
    pub toolpath_fea: bool,
    pub cam_sim: Option<f32>,
    pub solve: bool,
    pub code_diff: bool,
    pub width: u32,
    pub height: u32,
    pub out_path: PathBuf,
}

impl Default for SnapOpts {
    fn default() -> Self {
        Self {
            hand_demo: false,
            file: None,
            tab: Tab::View,
            theme: ThemePreset::Graphite,
            mode: RenderMode::Shaded,
            section: SectionAxis::None,
            section_frac: 0.52,
            explode: 0.0,
            latch_angle_deg: None,
            support_style: None,
            seam_style: None,
            reinforce_fea: false,
            guide_step: None,
            params: BTreeMap::new(),
            select_face: None,
            measure_faces: None,
            toolpath_fea: false,
            cam_sim: None,
            solve: false,
            code_diff: false,
            width: 1280,
            height: 800,
            out_path: PathBuf::from("app.png"),
        }
    }
}

pub(super) fn cmd_desktop(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut theme = ThemePreset::Omarchy;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--theme" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --theme requires a value");
                    return 2;
                };
                let Some(preset) = ThemePreset::from_str_name(v) else {
                    errln!("error: unknown theme '{v}'");
                    return 2;
                };
                theme = preset;
                i += 2;
            }
            "-h" | "--help" => {
                out!("{HELP_TEXT}");
                return 0;
            }
            arg if arg.starts_with('-') => {
                errln!("error: unknown option '{arg}'");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    errln!("error: unexpected extra argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }
    launch_desktop(file.as_deref(), theme)
}

pub(super) fn launch_desktop(target: Option<&str>, theme: ThemePreset) -> i32 {
    let state = match AppState::from_target(target, theme) {
        Ok(s) => s,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };
    let shared_vp = state.viewport.clone();
    let title = format!("parts — {}", state.doc.title);

    let spec = AppSpec {
        min_size: Some((960.0, 640.0)),
        poll: Some(poll_app),
        on_key: Some(ui::handle_key),
        ..AppSpec::without_init(title, (1280.0, 800.0), ui::view)
    };

    let app = spec
        .with_state(state)
        .args(std::iter::empty::<String>())
        .compositor(CadCompositor::new(shared_vp));

    if let Err(e) = app.try_run() {
        errln!("error: {e}");
        return 2;
    }
    0
}

fn poll_app(s: &mut AppState, now_secs: f64, tx: &mut Tx) -> bool {
    let mut changed = s.poll_watchers(now_secs);
    if s.joint_playing {
        let dt = if s.last_play_secs > 0.0 {
            (now_secs - s.last_play_secs).clamp(0.005, 0.25) as f32
        } else {
            0.033
        };
        s.last_play_secs = now_secs;
        s.step_joint_playback(dt);
        changed = true;
    } else {
        s.last_play_secs = 0.0;
    }
    tx.wake_after(Duration::from_millis(
        if s.hand_enabled && !s.hand_demo_active && (!s.hand_sleeping || s.hand_glasses.is_some()) {
            8
        } else if s.joint_playing {
            33
        } else if s.v6_drag_pending() {
            40
        } else if s.hand_sleeping {
            100
        } else {
            400
        },
    ));
    changed
}

fn overlay_mode(args: &[String], i: &mut usize) -> Option<RenderMode> {
    let name = if let Some(value) = args[*i].strip_prefix("--overlay=") {
        value
    } else {
        *i += 1;
        args.get(*i)?.as_str()
    };
    *i += 1;
    match name {
        "compliance" => Some(RenderMode::SafetyCompliance),
        "corrosion" => Some(RenderMode::EnvCorrosion),
        "metal-fab" => Some(RenderMode::MetalFabRisk),
        "buckle" => Some(RenderMode::BuckleWhirl),
        "tribology" => Some(RenderMode::TribologyContact),
        "radiation" => Some(RenderMode::OrbitalRadiation),
        "magneto" => Some(RenderMode::MagneticPlasma),
        _ => None,
    }
}

pub(super) fn cmd_render(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut opts = HeadlessRenderOpts {
        width: 1280,
        height: 840,
        ..HeadlessRenderOpts::default()
    };
    let mut theme = ThemePreset::Graphite;
    let mut overrides = BTreeMap::new();
    let mut select_face: Option<String> = None;
    let mut measure_faces: Option<(String, String)> = None;
    let mut toolpath_fea = false;
    let mut cam_sim_step: Option<f32> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut latch_deg: f32 = 0.0;
    let mut fea_load_n: f32 = 35.0;
    let mut fea_orientation = PrintOrientation::UprightZ;
    let mut fea_creep_hours: f32 = 0.0;

    let mut i = 0;
    while i < args.len() {
        if args[i] == "--overlay" || args[i].starts_with("--overlay=") {
            let Some(mode) = overlay_mode(args, &mut i) else {
                errln!(
                    "error: --overlay requires compliance|corrosion|metal-fab|buckle|tribology|radiation|magneto"
                );
                return 2;
            };
            opts.mode = mode;
            continue;
        }
        if let Some(mode) = V6Preview::from_flag(&args[i]) {
            opts.mode = mode;
            i += 1;
            continue;
        }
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
            "--views" => match take_val("--views", &mut i) {
                Ok(v) => match v.to_ascii_lowercase().as_str() {
                    "quad" => opts.quad = true,
                    "iso" => {
                        opts.quad = false;
                        opts.preset = ViewPreset::Iso;
                    }
                    "front" => {
                        opts.quad = false;
                        opts.preset = ViewPreset::Front;
                    }
                    "right" => {
                        opts.quad = false;
                        opts.preset = ViewPreset::Right;
                    }
                    "top" => {
                        opts.quad = false;
                        opts.preset = ViewPreset::Top;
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
            "--dfm" => {
                opts.mode = RenderMode::DfmOverhang;
                i += 1;
            }
            "--changes" | "--diff" => {
                opts.mode = RenderMode::SpatialDiff;
                i += 1;
            }
            "--fea" => {
                opts.mode = RenderMode::FeaStress;
                i += 1;
            }
            "--toolpath-fea" => {
                toolpath_fea = true;
                opts.mode = RenderMode::FeaStress;
                i += 1;
            }
            "--optimize" | "--topo" => {
                opts.mode = RenderMode::TopoDensity;
                i += 1;
            }
            "--measure" => {
                let (Some(fa), Some(fb)) = (args.get(i + 1), args.get(i + 2)) else {
                    errln!("error: --measure requires two face selectors (<face_a> <face_b>)");
                    return 2;
                };
                measure_faces = Some((fa.clone(), fb.clone()));
                i += 3;
            }
            "--thermal" => {
                opts.mode = RenderMode::Thermal;
                i += 1;
            }
            "--flow" | "--cfd" => {
                opts.mode = RenderMode::FlowVelocity;
                i += 1;
            }
            "--metrology-sim" => {
                opts.mode = RenderMode::MetrologyDev;
                i += 1;
            }
            "--mold-fill" => {
                opts.mode = RenderMode::MoldFill;
                i += 1;
            }
            "--optics-rf" => {
                opts.mode = RenderMode::OpticsRf;
                i += 1;
            }
            "--modal" => {
                opts.mode = RenderMode::ModalMode;
                i += 1;
            }
            "--cam-sim" => {
                let step = if let Some(v) = inline_val {
                    match v.parse::<f32>() {
                        Ok(s) if s.is_finite() => {
                            i += 1;
                            s.clamp(0.0, 1.0)
                        }
                        _ => {
                            errln!("error: invalid --cam-sim '{v}' (expected 0.0..1.0)");
                            return 2;
                        }
                    }
                } else if let Some(next) = args.get(i + 1)
                    && !next.starts_with('-')
                    && let Ok(s) = next.parse::<f32>()
                    && s.is_finite()
                {
                    i += 2;
                    s.clamp(0.0, 1.0)
                } else {
                    i += 1;
                    0.65
                };
                cam_sim_step = Some(step);
                opts.mode = RenderMode::CamStock;
            }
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
            "--load" => match take_val("--load", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(n) if n.is_finite() && n > 0.0 => fea_load_n = n,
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
            "--creep-hours" => match take_val("--creep-hours", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(h) if h.is_finite() && h >= 0.0 => fea_creep_hours = h,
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
            "--orientation" => {
                match take_val("--orientation", &mut i).and_then(|v| parse_print_orientation(&v)) {
                    Ok(OrientationArg::Single(o)) => fea_orientation = o,
                    Ok(OrientationArg::Compare) => {
                        errln!(
                            "error: --orientation compare is supported on `parts try`, not `parts render`"
                        );
                        return 2;
                    }
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--section" => match take_val("--section", &mut i) {
                Ok(v) => {
                    let Some(axis) = parse_section_axis(&v) else {
                        errln!("error: unknown --section '{v}'");
                        return 2;
                    };
                    opts.section_axis = axis;
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--section-frac" => match take_val("--section-frac", &mut i) {
                Ok(v) => {
                    let Ok(f) = v.parse::<f32>() else {
                        errln!("error: invalid --section-frac '{v}'");
                        return 2;
                    };
                    opts.section_frac = f.clamp(0.05, 0.95);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--explode" => match take_val("--explode", &mut i) {
                Ok(v) => {
                    let Ok(f) = v.parse::<f32>() else {
                        errln!("error: invalid --explode '{v}'");
                        return 2;
                    };
                    opts.explode = f.clamp(0.0, 2.0);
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
            "--select" => match take_val("--select", &mut i) {
                Ok(v) => select_face = Some(v),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            },
            "--theme" => match take_val("--theme", &mut i) {
                Ok(v) => {
                    let Some(preset) = ThemePreset::from_str_name(&v) else {
                        errln!("error: unknown theme '{v}'");
                        return 2;
                    };
                    theme = preset;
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
                    opts.width = n.clamp(128, 4096);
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
                    opts.height = n.clamp(128, 4096);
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
            arg if arg.starts_with('-') => {
                errln!("error: unknown option '{arg}' for render");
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
        errln!("usage: parts render <file> [options] -o <out.png>");
        return 2;
    };
    let out_path = out_path.unwrap_or_else(|| PathBuf::from("render.png"));

    let (doc, mesh, _) = match load_model_for_cli_at(&file, &overrides, latch_deg) {
        Ok(x) => x,
        Err(e) => {
            errln!("error: {e}");
            return 2;
        }
    };

    match opts.mode {
        mode if lifecycle::supports(mode) || continuum::supports(mode) => {
            let field = if continuum::supports(mode) {
                continuum::Cache::default().scalars(mode, &doc, &mesh)
            } else {
                lifecycle::Cache::default().scalars(mode, &doc, &mesh)
            };
            match field {
                Ok(values) => opts.set_custom_vertex_scalars(&values),
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            }
        }
        mode if V6Preview::supports(mode) => match V6Preview::compute(mode, &doc, &mesh) {
            Ok(p) => opts.set_custom_vertex_scalars(&p.scalars()),
            Err(e) => {
                errln!("error: {e}");
                return 2;
            }
        },
        RenderMode::MetrologyDev | RenderMode::MoldFill | RenderMode::OpticsRf => {
            match crate::state::V4Preview::compute(opts.mode, &doc, &mesh) {
                Ok(p) => {
                    opts.set_custom_vertex_scalars(&p.values);
                    opts.set_ray_overlay(&p.rays);
                    opts.set_clearance_cone(p.cone);
                }
                Err(e) => {
                    errln!("error: {e}");
                    return 2;
                }
            }
        }
        RenderMode::FeaStress => {
            if toolpath_fea {
                let bundle = multiphysics::run_toolpath_exact_fea(&doc, &mesh, fea_load_n);
                opts.stress_values =
                    Some(Arc::new(bundle.result.per_vertex_stress.vertex_stress_01));
            } else {
                let fea_cfg = FeaConfig {
                    material: FilamentKind::from_material_str(&doc.material),
                    orientation: fea_orientation,
                    creep_hours: fea_creep_hours,
                    load_n: fea_load_n,
                    ..FeaConfig::default()
                };
                let fea = parts_sim::solve_h8_mesh_fea(&doc, &mesh, &fea_cfg);
                opts.stress_values = Some(Arc::new(fea.stress_field.vertex_stress_01));
            }
        }
        RenderMode::TopoDensity => {
            let rep = parts_sim::optimize_part_for_doc(
                &doc,
                &mesh,
                0.45,
                MfgFilter::PrintOverhang {
                    max_angle_deg: 45.0,
                },
            );
            let field = multiphysics::project_topo_density_to_field(&rep, &mesh);
            opts.stress_values = Some(Arc::new(field.vertex_stress_01));
        }
        RenderMode::Thermal => {
            let bundle = multiphysics::run_thermal_and_cfd(&doc, &mesh, &overrides);
            opts.stress_values = Some(Arc::new(bundle.cht.thermal_field.vertex_stress_01));
        }
        RenderMode::FlowVelocity => {
            let bundle = multiphysics::run_thermal_and_cfd(&doc, &mesh, &overrides);
            opts.stress_values = Some(Arc::new(bundle.cfd.velocity_field.vertex_stress_01));
        }
        RenderMode::ModalMode => {
            let modal = multiphysics::run_modal(&doc, &mesh);
            opts.stress_values = Some(Arc::new(modal.mode_field.vertex_stress_01));
        }
        RenderMode::CamStock => {
            let bundle = multiphysics::run_cam_suite(&doc, &mesh, None);
            let overlay = multiphysics::build_cam_preview_overlay(
                &bundle.program,
                cam_sim_step.unwrap_or(0.65),
            );
            opts.cam_preview = Some(Arc::new(overlay));
        }
        _ => {}
    }

    if let Some((ref fa, ref fb)) = measure_faces {
        match parts_view::measure_face_paths(&mesh, fa, fb) {
            Ok(m) => {
                opts.set_caliper(Some(m));
            }
            Err(e) => {
                errln!("error: #REF! --measure failed: {e}");
                return 1;
            }
        }
    }

    let pal = theme.resolve();
    let (bg, grid, edge, accent) = pal.to_viewport_colors();
    opts.bg_color = bg;
    opts.grid_color = grid;
    opts.edge_color = edge;
    opts.accent_color = accent;
    if let Some(ref face_path) = select_face {
        opts.selected_face = mesh.face_by_path(face_path).map(|f| f.face_id);
    }

    let png = match parts_view::render_mesh_png(&mesh, &opts) {
        Ok(b) => b,
        Err(e) => {
            errln!("error: render failed: {e}");
            return 2;
        }
    };

    if let Err(e) = write_output_file(&out_path, &png) {
        errln!("error: {e}");
        return 2;
    }
    outln!(
        "Rendered {} ({}×{}, {} bytes)",
        out_path.display(),
        opts.width,
        opts.height,
        png.len()
    );
    0
}

pub(super) fn cmd_snap(args: &[String]) -> i32 {
    let mut opts = SnapOpts::default();
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--overlay" || args[i].starts_with("--overlay=") {
            let Some(mode) = overlay_mode(args, &mut i) else {
                errln!(
                    "error: --overlay requires compliance|corrosion|metal-fab|buckle|tribology|radiation|magneto"
                );
                return 2;
            };
            opts.mode = mode;
            continue;
        }
        if let Some(mode) = V6Preview::from_flag(&args[i]) {
            opts.mode = mode;
            i += 1;
            continue;
        }
        match args[i].as_str() {
            "--hand-demo" => {
                opts.hand_demo = true;
                i += 1;
            }
            "--tab" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --tab requires view|code|try|build");
                    return 2;
                };
                let Some(tab) = Tab::from_str_name(v) else {
                    errln!("error: unknown --tab '{v}'");
                    return 2;
                };
                opts.tab = tab;
                i += 2;
            }
            "--theme" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --theme requires a value");
                    return 2;
                };
                let Some(preset) = ThemePreset::from_str_name(v) else {
                    errln!("error: unknown --theme '{v}'");
                    return 2;
                };
                opts.theme = preset;
                i += 2;
            }
            "--dfm" => {
                opts.mode = RenderMode::DfmOverhang;
                i += 1;
            }
            "--diff" | "--changes" => {
                opts.mode = RenderMode::SpatialDiff;
                i += 1;
            }
            "--fea" => {
                opts.mode = RenderMode::FeaStress;
                i += 1;
            }
            "--toolpath-fea" => {
                opts.toolpath_fea = true;
                opts.mode = RenderMode::FeaStress;
                i += 1;
            }
            "--optimize" | "--topo" => {
                opts.mode = RenderMode::TopoDensity;
                i += 1;
            }
            "--measure" => {
                let (Some(fa), Some(fb)) = (args.get(i + 1), args.get(i + 2)) else {
                    errln!("error: --measure requires two face selectors (<face_a> <face_b>)");
                    return 2;
                };
                opts.measure_faces = Some((fa.clone(), fb.clone()));
                i += 3;
            }
            "--thermal" => {
                opts.mode = RenderMode::Thermal;
                i += 1;
            }
            "--flow" | "--cfd" => {
                opts.mode = RenderMode::FlowVelocity;
                i += 1;
            }
            "--metrology-sim" => {
                opts.mode = RenderMode::MetrologyDev;
                i += 1;
            }
            "--mold-fill" => {
                opts.mode = RenderMode::MoldFill;
                i += 1;
            }
            "--optics-rf" => {
                opts.mode = RenderMode::OpticsRf;
                i += 1;
            }
            "--modal" => {
                opts.mode = RenderMode::ModalMode;
                i += 1;
            }
            arg if arg == "--cam-sim" || arg.starts_with("--cam-sim=") => {
                let step = if let Some(v) = arg.strip_prefix("--cam-sim=") {
                    match v.parse::<f32>() {
                        Ok(s) if s.is_finite() => {
                            i += 1;
                            s.clamp(0.0, 1.0)
                        }
                        _ => {
                            errln!("error: invalid --cam-sim '{v}'");
                            return 2;
                        }
                    }
                } else if let Some(next) = args.get(i + 1)
                    && !next.starts_with('-')
                    && let Ok(s) = next.parse::<f32>()
                    && s.is_finite()
                {
                    i += 2;
                    s.clamp(0.0, 1.0)
                } else {
                    i += 1;
                    0.65
                };
                opts.cam_sim = Some(step);
                opts.mode = RenderMode::CamStock;
            }
            "--solve" => {
                opts.solve = true;
                i += 1;
            }
            "--latch" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<f32>().ok()) else {
                    errln!("error: --latch requires a numeric angle in degrees");
                    return 2;
                };
                opts.latch_angle_deg = Some(v.clamp(0.0, 95.0));
                i += 2;
            }
            "--support-style" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --support-style requires grid|tree");
                    return 2;
                };
                match parse_support_style(v) {
                    Ok(s) => opts.support_style = Some(s),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "--seam-style" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --seam-style requires aligned|scarf");
                    return 2;
                };
                match parse_seam_style(v) {
                    Ok(s) => opts.seam_style = Some(s),
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "--reinforce-fea" => {
                opts.reinforce_fea = true;
                i += 1;
            }
            "--guide-step" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<usize>().ok()) else {
                    errln!("error: --guide-step requires a step number");
                    return 2;
                };
                opts.guide_step = Some(v);
                i += 2;
            }
            "--code-diff" => {
                opts.code_diff = true;
                opts.tab = Tab::Code;
                i += 1;
            }
            "--section" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --section requires none|x|y|z");
                    return 2;
                };
                let Some(axis) = parse_section_axis(v) else {
                    errln!("error: unknown --section '{v}'");
                    return 2;
                };
                opts.section = axis;
                i += 2;
            }
            "--section-frac" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<f32>().ok()) else {
                    errln!("error: --section-frac requires a number");
                    return 2;
                };
                opts.section_frac = v.clamp(0.05, 0.95);
                i += 2;
            }
            "--explode" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<f32>().ok()) else {
                    errln!("error: --explode requires a number");
                    return 2;
                };
                opts.explode = v.clamp(0.0, 2.0);
                i += 2;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    errln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, v)) => {
                        opts.params.insert(k, v);
                    }
                    Err(e) => {
                        errln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "--select" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: --select requires a face path");
                    return 2;
                };
                opts.select_face = Some(v.clone());
                i += 2;
            }
            "--width" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    errln!("error: --width requires an integer");
                    return 2;
                };
                opts.width = v.clamp(640, 3840);
                i += 2;
            }
            "--height" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    errln!("error: --height requires an integer");
                    return 2;
                };
                opts.height = v.clamp(480, 2400);
                i += 2;
            }
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    errln!("error: -o requires an output path");
                    return 2;
                };
                opts.out_path = PathBuf::from(v);
                i += 2;
            }
            arg if arg.starts_with('-') => {
                errln!("error: unknown option '{arg}' for snap");
                return 2;
            }
            pos => {
                if opts.file.is_none() {
                    opts.file = Some(pos.to_string());
                } else {
                    errln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let png = match snap_to_png_bytes(&opts) {
        Ok(b) => b,
        Err(e) => {
            errln!("error: snap failed: {e}");
            return 2;
        }
    };

    if let Err(e) = write_output_file(&opts.out_path, &png) {
        errln!("error: {e}");
        return 2;
    }
    outln!(
        "Snapped {} ({}×{}, {} bytes)",
        opts.out_path.display(),
        opts.width,
        opts.height,
        png.len()
    );
    0
}

/// Renders a full headless Rune desktop window screenshot into PNG bytes.
pub fn snap_to_png_bytes(opts: &SnapOpts) -> Result<Vec<u8>, String> {
    let mut state = AppState::from_target(opts.file.as_deref(), opts.theme)?;
    if opts.hand_demo {
        state.set_hand_demo_pose();
    }
    for (k, v) in &opts.params {
        state.set_param_exact(k, *v);
    }
    if let Some(deg) = opts.latch_angle_deg {
        state.set_latch_angle(deg);
    }
    if let Some(style) = opts.support_style {
        state.slice_options.supports = true;
        state.set_support_style(style);
    }
    if let Some(style) = opts.seam_style {
        state.set_seam_style(style);
    }
    state.set_tab(opts.tab);
    if opts.reinforce_fea && !state.fea_reinforce_enabled {
        state.toggle_fea_reinforce();
    }
    if opts.toolpath_fea {
        state.run_toolpath_fea();
    } else if opts.cam_sim.is_some() || opts.mode == RenderMode::CamStock {
        state.enter_cam_stock_preview(opts.cam_sim);
    } else {
        state.set_render_mode(opts.mode);
        if let Some(e) = state.preview_error.take() {
            return Err(e);
        }
        if opts.mode == RenderMode::FeaStress || opts.tab == Tab::TryIt {
            state.refresh_fea();
        }
    }
    if opts.tab == Tab::TryIt {
        state.refresh_try_it();
    }
    if opts.solve {
        state.run_autonomous_solve();
    }
    if opts.tab == Tab::BuildIt {
        state.refresh_slicer_preview();
        state.refresh_guide();
        if let Some(step_num) = opts.guide_step
            && let Some(guide) = state.assembly_guide.as_ref()
            && !guide.steps.is_empty()
        {
            let idx = step_num.saturating_sub(1).min(guide.steps.len() - 1);
            state.active_guide_step = Some(idx);
        }
    }
    if let Ok(mut vp) = state.viewport.lock() {
        vp.section_axis = opts.section;
        vp.section_frac = opts.section_frac;
        vp.explode = opts.explode;
        vp.dirty = true;
    }
    if let Some(face) = &opts.select_face {
        state.select_face_by_path(face);
    }
    if let Some((ref fa, ref fb)) = opts.measure_faces {
        state.measure_face_paths(fa, fb)?;
    }
    state.show_code_diff(opts.code_diff);

    snap_state_to_png_bytes(state, opts.width, opts.height)
}

/// Renders an already-constructed `AppState` into headless Rune desktop window PNG bytes.
pub fn snap_state_to_png_bytes(
    state: AppState,
    width: u32,
    height: u32,
) -> Result<Vec<u8>, String> {
    let is_dark = state.palette.is_dark;
    let shared_vp = state.viewport.clone();
    let mut compositor = CadCompositor::<AppState>::new(shared_vp);

    let gpu = Gpu::try_with_features(Gpu::instance(), None, compositor.features())
        .or_else(|_| Gpu::try_with_features(Gpu::instance(), None, rune_gpu::Features::empty()))
        .map_err(|e| format!("failed to create headless GPU: {e:?}"))?;

    let w = width.max(640);
    let h = height.max(480);
    let mut rt = Runtime::new(
        state,
        ui::view,
        (w as f32, h as f32),
        Env::new(is_dark, 1.0),
    );
    let mut renderer = Renderer::new(&gpu.device, OFFSCREEN_FORMAT);
    renderer.attach_text(&mut rt.text.atlas);
    let off = Offscreen::new(&gpu.device, w, h);

    // Frame 1: settles layout and captures exact viewport rect.
    run_offscreen_frame(
        &mut compositor,
        &mut rt,
        &gpu,
        &mut renderer,
        &off,
        0.0,
        false,
    );
    let settled_rect = rt.presented("cad_viewport").map(|(r, _)| r).or_else(|| {
        rt.state
            .viewport
            .lock()
            .ok()
            .map(|vp| vp.last_viewport_rect)
            .filter(|r| r[2] > 1.0 && r[3] > 1.0)
    });
    if let Some(rect) = settled_rect {
        rt.update(|s, tx| {
            s.set_viewport_rect(rect);
            tx.settle();
        });
    }

    // Frame 2: paints full Rune UI + 3D viewport at settled rect + projected pins.
    let rgba = run_offscreen_frame(
        &mut compositor,
        &mut rt,
        &gpu,
        &mut renderer,
        &off,
        0.016,
        true,
    )
    .ok_or_else(|| "missing offscreen readback".to_string())?;

    parts_view::encode_png(w, h, &rgba)
}

fn run_offscreen_frame(
    compositor: &mut CadCompositor<AppState>,
    rt: &mut Runtime<AppState>,
    gpu: &Gpu,
    ui_renderer: &mut Renderer,
    off: &Offscreen,
    dt: f64,
    readback: bool,
) -> Option<Vec<u8>> {
    rt.frame(dt);
    let mut encoder = gpu.device.create_command_encoder(&Default::default());
    let mut frame = Frame {
        device: &gpu.device,
        queue: &gpu.queue,
        encoder: &mut encoder,
        target: &off.view,
        format: OFFSCREEN_FORMAT,
        size: (off.width, off.height),
        dt,
        update_ms: 0.0,
        rt,
        ui: ui_renderer,
    };
    compositor.render(&mut frame);
    if readback {
        off.copy(&mut encoder);
    }
    ui_renderer.submit(&gpu.queue, encoder);
    if readback {
        Some(off.read(&gpu.device))
    } else {
        None
    }
}
