//! Readouts that float over the model: the caliper, the face sheet, pins, colour keys and solver
//! results.

use super::controls::{
    Glyph, SliderLook, divider, face_path, fact, floating, floating_solid, glyph, quantity,
    quiet_button, sans_width, severity_glyph, slider, soft_button,
};
use super::frontier::{frontier_readout, legend_entries};
use super::lifecycle::{self, lifecycle_keys, lifecycle_readout};
use super::sidebar::pin_badge;
use super::words::{plural, surface_name, thousands, typographic};
use super::{FIGURE, Frame, LABEL, META, META_NUM, META_STRONG, MONO, MONO_ADVANCE, MONO_SMALL};
use crate::multiphysics;
use crate::state::{AppState, Tab, V6Preview};
use crate::theme::{Palette, blend};
use parts_geom::{DiffTag, FaceMeta, SurfaceKind, Vec3};
use parts_proof::Severity;
use parts_view::RenderMode;
use rune::{Align, Color, El, Shape, TextStyle, canvas, col, el, row, text};

/// Compact floating CAM simulation progress scrubber + post readout while `RenderMode::CamStock`
/// is active in the View tab.
pub(super) fn cam_stock_pill(s: &AppState, p: &Palette) -> Option<El> {
    if s.render_mode() != RenderMode::CamStock {
        return None;
    }
    let post = multiphysics::cam_post_display(s.cam_post);
    let pct = (s.cam_sim_progress * 100.0).round() as u32;
    let (sev, summary) = match &s.cam_bundle {
        Some(b) => {
            let ver = &b.program.verification;
            let s_ver = if ver.gouge_free && ver.clamp_clear {
                Severity::Pass
            } else {
                Severity::Fail
            };
            let tag = if ver.gouge_free && ver.clamp_clear {
                "0 gouges".to_string()
            } else if !ver.gouge_free {
                format!("#GOUGE! {:.2} mm", ver.max_gouge_mm)
            } else {
                format!("#CLAMP! {} hits", ver.clamp_collisions)
            };
            (
                s_ver,
                format!(
                    "{post} · {} ops · {:.1} min · {tag}",
                    b.program.operations.len(),
                    b.program.total_time_min
                ),
            )
        }
        None => (Severity::Warn, format!("{post} · not simulated yet")),
    };

    let pill = row()
        .key("cam_sim_pill")
        .h(34.0)
        .px(11.0)
        .gap(10.0)
        .items_center()
        .radius(p.rounded(1.6))
        .child(severity_glyph(sev, 12.0, p))
        .child(
            text(summary)
                .font(META_STRONG.features("'tnum' 1"))
                .color(p.text),
        )
        .child(divider(p))
        .child(text("Stock sim").font(META).color(p.text_muted))
        .child(row().w(116.0).child(slider(
            "cam_sim_scrubber".to_string(),
            SliderLook {
                frac: s.cam_sim_progress,
                origin: None,
                fill: p.text_muted,
            },
            p,
            AppState::set_cam_sim_progress,
        )))
        .child(
            text(format!("{pct}%"))
                .w(32.0)
                .align(Align::End)
                .font(MONO_SMALL)
                .color(p.text),
        );
    Some(floating_solid(pill, p))
}

/// The melt front just after the gate and just before the last pocket, as the shader paints them.
fn mold_front() -> [Color; 2] {
    [Color::srgb_u8(255, 84, 10), Color::srgb_u8(26, 97, 255)]
}

/// A swatch for a colour that runs into another.
fn ramp([from, to]: [Color; 2]) -> El {
    const STEPS: usize = 13;
    let mut shape = Shape::new();
    for step in 0..STEPS {
        let ink = blend(from, to, step as f32 / (STEPS - 1) as f32);
        shape = shape.rect([step as f32 * 2.0, 0.0, 2.0, 8.0], ink);
    }
    canvas(shape.view_box(STEPS as f32 * 2.0, 8.0)).size(STEPS as f32 * 2.0, 8.0)
}

/// What a scan, mold, sensor, frontier or lifecycle overlay came to, in one line.
pub(super) struct LabReadout {
    /// `None` where the input is assumed or simulated: that proves nothing either way.
    pub(super) severity: Option<Severity>,
    pub(super) figures: String,
    /// What the figures are about, set apart and quieter.
    pub(super) note: Option<String>,
    pub(super) help: String,
}

pub(super) fn lab_readout(s: &AppState) -> Option<LabReadout> {
    let mode = s.render_mode();
    if V6Preview::supports(mode) {
        return frontier_readout(s);
    }
    if lifecycle::supports(mode) {
        return lifecycle_readout(s);
    }
    if !matches!(
        mode,
        RenderMode::MetrologyDev | RenderMode::MoldFill | RenderMode::OpticsRf
    ) {
        return None;
    }
    if let Some(err) = &s.preview_error {
        return Some(LabReadout {
            severity: Some(Severity::Warn),
            figures: typographic(err.lines().next().unwrap_or(err)),
            note: None,
            help: err.clone(),
        });
    }
    match mode {
        RenderMode::MetrologyDev => scan_readout(s),
        RenderMode::MoldFill => mold_readout(s),
        _ => sensor_readout(s),
    }
}

/// Shows a real sibling scan (`<stem>.scan.ply` / `.ply` / `.scan.xyz`) with its true verdict,
/// or labels the fallback synthetic preview as simulated and never calls it a pass.
fn scan_readout(s: &AppState) -> Option<LabReadout> {
    let scan = s.v4_scan_report.as_ref()?;
    let (over, under) = (scan.max_positive_mm, scan.max_negative_mm);
    let worst = if over.abs() >= under.abs() {
        over
    } else {
        under
    };
    let missed = scan.diagnostics.len();
    let gdt = if missed > 0 {
        format!(
            "#METROLOGY! {missed} {}",
            plural(missed, "feature", "features")
        )
    } else if scan.gdt.planes.is_empty() && scan.gdt.cylinders.is_empty() {
        "GD&T not measured".to_string()
    } else {
        "0 GD&T faults".to_string()
    };
    let sign = if worst < 0.0 { '−' } else { '+' };
    let (severity, note, help) = if let Some(ref src) = s.v4_scan_source {
        let sev = if missed > 0 || !scan.passed {
            Severity::Fail
        } else {
            Severity::Pass
        };
        (
            Some(sev),
            Some(format!("Measured scan · {src}")),
            "Loaded from a sibling scan file beside this model and aligned to the B-rep solid \
             with point-to-plane ICP. Run `parts scan-diff --cal-out` to fit printer shrinkage"
                .to_string(),
        )
    } else {
        (
            (missed > 0 || !scan.passed).then_some(Severity::Fail),
            Some("Simulated scan".to_string()),
            "A made-up scan with sensor noise, to show what a comparison looks like. Place a \
             `<name>.scan.ply` file beside this model (or run `parts scan-diff`) to inspect a \
             real part"
                .to_string(),
        )
    };
    Some(LabReadout {
        severity,
        figures: format!(
            "ICP RMS {:.3} mm · Max dev {sign}{:.3} mm · {gdt}",
            scan.rms_mm,
            worst.abs()
        ),
        note,
        help,
    })
}

fn mold_readout(s: &AppState) -> Option<LabReadout> {
    let mold = s.v4_mold_report.as_ref()?;
    let (fill, audit) = (&mold.fill, &mold.audit);
    let steep = |note: &&String| note.contains("#DRAFT!");
    let shallow = audit.diagnostics.iter().filter(steep).count();
    // A short shot is a failure however good the draft is.
    let short = fill.fill_fraction < 0.999;
    let draft = match shallow {
        0 => "Draft OK".to_string(),
        n => format!("#DRAFT! {n} {}", plural(n, "face", "faces")),
    };
    // What else the audit found, such as a wall that would sink, by its code.
    let mut others: Vec<&str> = audit
        .diagnostics
        .iter()
        .filter(|note| !steep(note))
        .filter_map(|note| note.split_whitespace().next())
        .filter(|word| word.starts_with('#'))
        .collect();
    others.sort_unstable();
    others.dedup();
    let severity = if short || shallow > 0 {
        Severity::Fail
    } else if audit.diagnostics.is_empty() {
        Severity::Pass
    } else {
        Severity::Warn
    };
    // Rounded down: 99.96% is not a full cavity.
    let filled = (fill.fill_fraction * 1000.0).floor() / 10.0;
    let filled = if short {
        format!("{filled:.1}%")
    } else {
        "100%".to_string()
    };
    let tonnes = fill.clamping_tonnes;
    let mut facts = vec![
        format!("Fill {filled}"),
        format!("Clamp {tonnes:.*} t", if tonnes < 1.0 { 2 } else { 1 }),
        format!(
            "Cycle {:.0} s",
            fill.fill_time_s + mold.cooling.cooling_time_s
        ),
        draft,
    ];
    facts.extend(others.into_iter().map(str::to_string));
    let part = s
        .mesh
        .parts
        .iter()
        .find(|part| part.part_id == mold.parting.part_id);
    let mut help = "One part is molded at a time. The cycle is filling and cooling, without \
                    opening and ejecting"
        .to_string();
    for note in audit.diagnostics.iter().take(3) {
        help += &format!(". {note}");
    }
    Some(LabReadout {
        severity: Some(severity),
        figures: facts.join(" · "),
        note: part.map(|part| {
            if s.mesh.parts.len() > 1 {
                format!("{} only", part.name)
            } else {
                part.name.clone()
            }
        }),
        help,
    })
}

/// The worst sensor and the worst antenna. One the file does not declare is assumed on top of the
/// model, which the readout says.
fn sensor_readout(s: &AppState) -> Option<LabReadout> {
    let declared = s.v4_declarations();
    let (optics, rf) = (&s.v4_optics_reports, &s.v4_rf_reports);
    if optics.is_empty() && rf.is_empty() {
        return None;
    }
    let blocked = optics
        .iter()
        .map(|r| r.occluded_percent)
        .fold(0.0, f32::max);
    let clipped = optics.iter().any(|r| r.diagnostic.is_some());
    let shadowed = rf.iter().any(|r| r.diagnostic.is_some());
    let mut fov = format!("FOV {blocked:.1}% blocked");
    if clipped {
        fov = format!("#FOV_CLIP! {fov}");
    }
    let keepout = if shadowed {
        "#RF_BLOCKED!"
    } else {
        "RF keepout clear"
    };
    let note = match (declared.optics.is_empty(), declared.rf.is_empty()) {
        (true, true) => Some("Assumed camera and antenna"),
        (true, false) => Some("Assumed camera"),
        (false, true) => Some("Assumed antenna"),
        (false, false) => None,
    };
    let severity = match (clipped || shadowed, note) {
        (true, None) => Some(Severity::Fail),
        (true, Some(_)) => Some(Severity::Warn),
        (false, None) => Some(Severity::Pass),
        (false, Some(_)) => None,
    };
    let mut faces: Vec<&str> = optics
        .iter()
        .flat_map(|r| &r.offending_faces)
        .chain(rf.iter().flat_map(|r| &r.offending_faces))
        .map(String::as_str)
        .collect();
    faces.sort_unstable();
    faces.dedup();
    let help = if faces.is_empty() {
        "Share of the field of view that the model covers, and whether anything conductive is too \
         close to the antenna"
            .to_string()
    } else {
        faces.truncate(6);
        format!("In the way: {}", faces.join(", "))
    };
    Some(LabReadout {
        severity,
        figures: format!("{fov} · {keepout}"),
        note: note.map(str::to_string),
        help,
    })
}

/// The one line under the toolbar while one of those overlays colours the model.
pub(super) fn lab_pill(s: &AppState, p: &Palette, room: f32) -> Option<El> {
    let readout = lab_readout(s)?;
    let mark = match readout.severity {
        Some(severity) => severity_glyph(severity, 12.0, p),
        None => glyph(Glyph::Caliper, 12.0, p.text_muted),
    };
    let mut pill = row()
        .key("lab_readout")
        .min_h(34.0)
        .max_w(room)
        .px(11.0)
        .py(7.0)
        .gap(10.0)
        .items_center()
        .radius(p.rounded(1.6))
        .help(readout.help)
        .child(mark)
        .child(
            text(readout.figures)
                .font(META_STRONG.features("'tnum' 1"))
                .color(p.text)
                .wrap()
                .min_w(0.0)
                .shrink(),
        );
    if let Some(note) = readout.note {
        pill = pill
            .child(divider(p))
            .child(text(note).font(META).color(p.text_muted));
    }
    Some(floating_solid(pill, p))
}

/// Whether a flat face at `at` has its back to the camera, so something else is drawn there.
pub(super) fn looks_away(s: &AppState, face: &FaceMeta, at: Vec3) -> bool {
    let eye = s.viewport.lock().ok().map(|vp| vp.camera.eye());
    matches!(face.kind, SurfaceKind::Plane)
        && eye.is_some_and(|eye| eye.sub(at).dot(face.normal) < 0.0)
}

pub(super) fn pin_markers(s: &AppState, p: &Palette) -> Vec<El> {
    const SIZE: f32 = 22.0;
    let [vw, vh] = s.active_viewport_size();
    if vw <= 40.0 || vh <= 40.0 {
        return Vec::new();
    }
    let explode = s.explode_amount();
    let mut out = Vec::new();
    for (idx, pin) in s.sidecar.pins.iter().enumerate() {
        let Some(face) = s.mesh.face_by_path(&pin.face) else {
            continue;
        };
        let at = face
            .centroid
            .add(s.mesh.part_explode_offset(face.part_id, explode));
        let Some([sx, sy]) = s.project_point_in_viewport(at) else {
            continue;
        };
        let inside = (14.0..=vw - 14.0).contains(&sx) && (14.0..=vh - 14.0).contains(&sy);
        if !inside {
            continue;
        }
        let selected = s.selected_face == Some(face.face_id);
        let face_id = face.face_id;
        // Its pin stays within reach, but hollow, so it is not read as a note on the face in front.
        let badge = if looks_away(s, face, at) && !selected && !pin.resolved {
            el().size(SIZE, SIZE)
                .radius(SIZE * 0.5)
                .center()
                .fill(p.sidebar)
                .border(1.0, p.border_strong)
                .child(
                    text((idx + 1).to_string())
                        .font(META_NUM)
                        .color(p.text_muted),
                )
        } else {
            pin_badge(idx + 1, SIZE, selected, pin.resolved, p)
        };
        out.push(
            badge
                .key(format!("vp_pin_{idx}"))
                .absolute(sx - SIZE * 0.5, sy - SIZE * 0.5)
                .shadow(3.0, 10.0, p.shadow)
                .outline(1.5, 0.0, p.sidebar.alpha(0.55))
                .label(format!("Pin {} on {}", idx + 1, pin.face))
                .on_press(move |st: &mut AppState| st.select_face(Some(face_id))),
        );
    }
    out
}

/// Colour key for the two analysis modes; the shaded view needs none. In the View tab the changes
/// key also carries the figures behind it. The swatches match the viewport shader.
pub(super) fn mode_legend(s: &AppState, p: &Palette, frame: Frame, inspect: bool) -> Option<El> {
    let neutral = if p.is_dark {
        Color::srgb_u8(132, 134, 137)
    } else {
        Color::srgb_u8(180, 183, 188)
    };
    let red = Color::srgb_u8(239, 68, 68);
    let amber = Color::srgb_u8(245, 158, 11);
    // Centred in the stage, or beside the axis gizmo in its corner where the stage is narrow.
    let (gizmo, margin) = if !inspect && frame.compact {
        (84.0, 14.0)
    } else {
        (0.0, 0.0)
    };
    let mode = s.render_mode();
    if matches!(mode, RenderMode::Thermal | RenderMode::FlowVelocity) && s.cht_report.is_none() {
        let legend = row()
            .h(30.0)
            .px(12.0)
            .items_center()
            .child(
                text("No heat source declared — add `heat 10 W on face`")
                    .font(META_STRONG)
                    .color(p.text_muted),
            )
            .key("mode_legend")
            .radius(p.rounded(1.5));
        return Some(
            row()
                .key("mode_legend_dock")
                .pin(Some(gizmo), None, Some(margin), Some(14.0))
                .justify_center()
                .hover_passes_below()
                .wheel_passes_below()
                .child(floating(legend, p)),
        );
    }
    let entries: &[(&str, Color)] = match mode {
        RenderMode::Shaded => return None,
        // Drawn from `frontier::legend_entries` and `lifecycle_keys` below.
        RenderMode::EmField
        | RenderMode::MpmDamage
        | RenderMode::MultiphaseSeal
        | RenderMode::BatteryThermal
        | RenderMode::CompressibleMach
        | RenderMode::DurabilityRisk
        | RenderMode::SafetyCompliance
        | RenderMode::EnvCorrosion
        | RenderMode::MetalFabRisk => &[],
        // Without a result the model keeps its own colours, and a key would explain nothing.
        RenderMode::MetrologyDev if s.v4_scan_report.is_none() => return None,
        RenderMode::MoldFill if s.v4_mold_report.is_none() => return None,
        RenderMode::OpticsRf if s.v4_optics_reports.is_empty() && s.v4_rf_reports.is_empty() => {
            return None;
        }
        RenderMode::MetrologyDev => &[
            ("Under", Color::srgb_u8(20, 77, 255)),
            ("In tol", Color::srgb_u8(5, 212, 120)),
            ("Over", Color::srgb_u8(245, 13, 48)),
        ],
        RenderMode::MoldFill => &[
            ("Gate", Color::srgb_u8(255, 250, 158)),
            ("Mid", mold_front()[0]),
            ("Last / Air trap", Color::srgb_u8(242, 10, 158)),
        ],
        RenderMode::OpticsRf => &[
            ("Clear", Color::srgb_u8(26, 224, 255)),
            ("Blocked", Color::srgb_u8(255, 38, 51)),
        ],
        RenderMode::DfmOverhang => &[("Under 30°", neutral), ("30–48°", amber), ("Over 48°", red)],
        RenderMode::SpatialDiff => &[
            ("Unchanged", neutral),
            ("Added", Color::srgb_u8(34, 197, 94)),
            ("Removed", red),
            ("Shifted", amber),
        ],
        RenderMode::FeaStress => &[
            ("Low", Color::srgb_u8(37, 99, 235)),
            ("Mid", Color::srgb_u8(132, 204, 22)),
            ("High", amber),
            ("Peak", red),
        ],
        RenderMode::Thermal => &[
            ("Ambient", Color::srgb_u8(20, 12, 46)),
            ("Warm", Color::srgb_u8(168, 42, 108)),
            ("Hot", Color::srgb_u8(242, 118, 34)),
            ("Peak °C", Color::srgb_u8(252, 248, 178)),
        ],
        RenderMode::FlowVelocity => &[
            ("Stagnant", Color::srgb_u8(12, 34, 92)),
            ("Mid m/s", Color::srgb_u8(18, 148, 168)),
            ("Fast", Color::srgb_u8(94, 214, 152)),
            ("Peak", Color::srgb_u8(232, 250, 224)),
        ],
        RenderMode::ModalMode => &[
            ("−Disp", Color::srgb_u8(46, 104, 214)),
            ("Node 0", neutral),
            ("+Disp", Color::srgb_u8(226, 66, 52)),
        ],
        RenderMode::TopoDensity => &[
            ("Removable", Color::srgb_u8(37, 41, 51)),
            ("Rib", Color::srgb_u8(42, 161, 152)),
            ("Load path", Color::srgb_u8(240, 180, 41)),
            ("Spine", Color::srgb_u8(255, 244, 194)),
        ],
        RenderMode::CamStock => &[
            ("Billet", Color::srgb_u8(120, 133, 145)),
            ("Machined", Color::srgb_u8(191, 212, 222)),
            ("Rest", Color::srgb_u8(245, 156, 43)),
            ("Gouge", red),
        ],
    };
    let frontier = V6Preview::supports(mode);
    let entries: Vec<(&str, Color, Option<Color>)> = if frontier {
        let ink = |[r, g, b]: [u8; 3]| Color::srgb_u8(r, g, b);
        let entries = legend_entries(s)?.iter();
        entries
            .map(|(label, from, to)| (*label, ink(*from), to.map(ink)))
            .collect()
    } else if lifecycle::supports(mode) {
        lifecycle_keys(s, p)?
    } else {
        let one = |&(label, color): &(&'static str, Color)| {
            // Everything between the gate and the last pocket runs from hot to cold.
            let front = mode == RenderMode::MoldFill && label == "Mid";
            (label, color, front.then(|| mold_front()[1]))
        };
        entries.iter().map(one).collect()
    };
    // Bright stock, toolpaths and saturated fields fill the stage right behind this key.
    let busy = mode == RenderMode::CamStock || frontier || lifecycle::supports(mode);
    let mut keys = row().gap(14.0).items_center();
    for (label, color, to) in entries {
        keys = keys.child(
            row()
                .gap(6.0)
                .items_center()
                .child(if let Some(to) = to {
                    ramp([color, to])
                } else {
                    el().size(8.0, 8.0)
                        .radius(p.rounded(0.35))
                        .fill(color)
                        // The lowest step of a scale can be as dark as the panel under it.
                        .border(1.0, p.text.alpha(0.22))
                })
                .child(text(label).font(META_STRONG).color(if busy {
                    p.text
                } else {
                    p.text_muted
                })),
        );
    }

    let figures = (inspect && mode == RenderMode::SpatialDiff).then(|| {
        text(change_figures(s))
            .key("change_figures")
            .font(META_STRONG.features("'tnum' 1"))
            .color(p.text)
            .help("IoU: how much of the two solids' volume coincides")
    });
    // The figures join the key on one line where the docks leave room, and sit above it elsewhere.
    let legend = match figures {
        Some(figures) if frame.content_w() < 1000.0 => col()
            .px(12.0)
            .py(8.0)
            .gap(6.0)
            .items_center()
            .child(figures)
            .child(keys),
        Some(figures) => row()
            .h(30.0)
            .px(12.0)
            .gap(12.0)
            .items_center()
            .child(keys)
            .child(divider(p))
            .child(figures),
        None => row().h(30.0).px(12.0).items_center().child(keys),
    }
    .key("mode_legend")
    .radius(p.rounded(1.5));
    // The lifecycle keys carry the longest words. In a narrow stage they start beside the gizmo,
    // clear of the view presets.
    let (dock, left) = if frame.compact && lifecycle::supports(mode) {
        (row().justify_start(), 84.0)
    } else {
        (row().justify_center(), gizmo)
    };
    Some(
        dock.key("mode_legend_dock")
            .pin(Some(left), None, Some(margin), Some(14.0))
            .hover_passes_below()
            .wheel_passes_below()
            .child(if busy {
                floating_solid(legend, p)
            } else {
                floating(legend, p)
            }),
    )
}

/// The measured change in a few words: `IoU 93.7% · 2 bores shifted`.
pub(super) fn change_figures(s: &AppState) -> String {
    if !s.has_unsaved_edits() {
        return "Matches the kept file".to_string();
    }
    let Some(report) = &s.changes else {
        return "No kept solid to compare with".to_string();
    };
    let bores = |n: usize| plural(n, "bore", "bores");
    let mut out = format!("IoU {:.1}%", report.iou * 100.0);
    match (report.bores_shifted, report.bores_resized) {
        (0, 0) => {}
        (n, 0) => out += &format!(" · {n} {} shifted", bores(n)),
        (0, n) => out += &format!(" · {n} {} resized", bores(n)),
        (moved, sized) => {
            out += &format!(" · {moved} {} shifted, {sized} resized", bores(moved));
        }
    }
    out
}

/// A measurement as the engine words it, taken apart: the figure, what it is, and what else was
/// measured along the way. `Center pitch: 54.000 mm · Ø4.50 / Ø4.50 mm` leads with `54.000 mm`.
pub(super) fn caliper_figures(summary: &str) -> (&str, &str, String) {
    let (label, rest) = summary.split_once(": ").unwrap_or(("", summary));
    let (first, more) = rest.split_once(" · ").unwrap_or((rest, ""));
    // An angle rides along in brackets behind the distance.
    let (figure, angle) = match first.split_once(" (") {
        Some((figure, angle)) => (figure, angle.trim_end_matches(')')),
        None => (first, ""),
    };
    let specs = [angle, more].into_iter().filter(|spec| !spec.is_empty());
    (figure, label, specs.collect::<Vec<_>>().join(" · "))
}

/// The digital caliper's readout under the toolbar: what to click next, then what it measured.
/// Its secondary figures move to a second line where `room` runs out.
pub(super) fn caliper_pill(s: &AppState, p: &Palette, room: f32) -> Option<El> {
    if !s.caliper_mode && s.caliper_measurement.is_none() {
        return None;
    }
    let mark = glyph(Glyph::Caliper, 13.0, p.caliper_ink());
    let close = quiet_button("btn_caliper_clear", p)
        .size(22.0, 22.0)
        .center()
        .label("Close caliper")
        .help("Close caliper (Esc)")
        .on_press(|st: &mut AppState| {
            st.clear_caliper();
            st.caliper_mode = false;
        })
        .child(glyph(Glyph::Close, 11.0, p.text_dim));
    let bar = |content: El| {
        row()
            .key("caliper_pill")
            .min_h(34.0)
            .max_w(room)
            .pl(11.0)
            .pr(6.0)
            .gap(8.0)
            .items_center()
            .radius(p.rounded(1.6))
            .child(mark)
            .child(content)
    };

    let Some(m) = &s.caliper_measurement else {
        let anchor = s.caliper_anchor_face.and_then(|id| s.mesh.face_by_id(id));
        let prompt = match anchor {
            Some(face) => row()
                .gap(8.0)
                .items_baseline()
                .child(face_path(&face.path, p))
                .child(
                    text("Click the second face")
                        .font(META_STRONG)
                        .color(p.text_muted),
                ),
            None => row().child(
                text("Click two faces to measure")
                    .font(META_STRONG)
                    .color(p.text_muted),
            ),
        };
        return Some(floating(bar(prompt).child(close), p));
    };

    let (figure, label, specs) = caliper_figures(&m.summary);
    let mono_w = |shown: &str, size: f32| shown.chars().count() as f32 * size * MONO_ADVANCE;
    // Around the words: the glyph, `Copy`, the close button, the divider and every gap.
    const AROUND: f32 = 176.0;
    let wide = mono_w(figure, FIGURE.size)
        + sans_width(label, META.size)
        + mono_w(&specs, MONO_SMALL.size)
        + AROUND
        <= room;
    let lead = row()
        .gap(8.0)
        .items_baseline()
        .child(text(figure).font(FIGURE).color(p.text))
        .child(text(label).font(META).color(p.text_muted));
    let specs = (!specs.is_empty()).then(|| text(specs).font(MONO_SMALL).color(p.text_muted));
    let words = match specs {
        None => lead,
        Some(specs) if wide => row()
            .gap(10.0)
            .items_center()
            .child(lead)
            .child(divider(p))
            .child(specs),
        Some(specs) => col().py(7.0).gap(3.0).child(lead).child(specs),
    }
    .help(m.agent_snippet.clone());
    let copy = soft_button("btn_caliper_copy", p)
        .h(22.0)
        .px(8.0)
        .ml(4.0)
        .fill(p.on_panel())
        .help("Copy the measurement with both face names")
        .on_press(AppState::copy_caliper_snippet)
        .child(text("Copy").font(META_STRONG).color(p.text));
    Some(floating(
        bar(words).child(row().gap(4.0).items_center().child(copy).child(close)),
        p,
    ))
}

pub(super) fn face_sheet(s: &AppState, face: &FaceMeta, p: &Palette) -> El {
    let over = face.overhang_deg > s.cal.max_overhang_deg;
    let part = s
        .mesh
        .parts
        .iter()
        .find(|part| part.part_id == face.part_id)
        .map_or(face.part_name.as_str(), |part| part.label.as_str());

    let mut facts = col().w_full().gap(7.0);
    let (kind, diameter) = surface_name(face.kind);
    facts = facts.child(fact(
        "Surface",
        text(kind).font(META_STRONG).color(p.text),
        p,
    ));
    if let Some(d) = diameter {
        facts = facts.child(fact("Diameter", quantity(format!("{d:.2} mm"), p.text), p));
    }
    facts = facts
        .child(fact(
            "Area",
            quantity(format!("{} mm²", thousands(face.area_mm2, 1)), p.text),
            p,
        ))
        .child(fact(
            "Overhang",
            row()
                .gap(5.0)
                .items_center()
                .child(if over {
                    severity_glyph(Severity::Warn, 12.0, p)
                } else {
                    el()
                })
                .child(quantity(
                    format!("{:.1}°", face.overhang_deg),
                    if over { p.warn } else { p.text },
                )),
            p,
        ));
    // Only the Changes view measures faces against the kept file, so only it reports on them.
    let change = match face.diff {
        DiffTag::Added => Some(("Added", p.pass)),
        DiffTag::Removed => Some(("Removed", p.fail)),
        DiffTag::Shifted => Some(("Shifted", p.warn)),
        DiffTag::Unchanged => None,
    };
    if let (Some(report), Some((label, ink))) = (&s.changes, change) {
        let mut value = row()
            .gap(6.0)
            .items_baseline()
            .child(text(label).font(META_STRONG).color(ink));
        if let Some(drift) = report.drifts.iter().find(|d| d.face_path == face.path) {
            let resized = drift.new_diameter_mm - drift.old_diameter_mm;
            value = value.child(quantity(
                if resized.abs() > 0.005 {
                    typographic(&format!("Ø {resized:+.2} mm"))
                } else {
                    format!("{:.2} mm", drift.center_shift_mm)
                },
                p.text,
            ));
        }
        facts = facts.child(fact("Change", value, p));
    }

    let sheet = col()
        .key("selected_face_card")
        .pin(None, Some(14.0), Some(14.0), None)
        .w(236.0)
        .padding(14.0)
        .gap(12.0)
        .radius(p.rounded(1.8))
        .child(
            row()
                .w_full()
                .items_start()
                .justify_between()
                .gap(8.0)
                .child(
                    col()
                        .grow(1.0)
                        .min_w(0.0)
                        .gap(2.0)
                        .child(text(&face.path).font(MONO).color(p.text).wrap_anywhere())
                        .child(text(part).font(META).color(p.text_dim).wrap()),
                )
                .child(
                    quiet_button("close_face_card", p)
                        .size(20.0, 20.0)
                        .center()
                        .mr(-4.0)
                        .mt(-3.0)
                        .label("Clear selection")
                        .help("Clear selection (Esc)")
                        .on_press(|st: &mut AppState| st.select_face(None))
                        .child(glyph(Glyph::Close, 12.0, p.text_dim)),
                ),
        )
        .child(facts)
        .child(
            row()
                .w_full()
                .gap(6.0)
                .child(
                    soft_button("face_card_pin", p)
                        .grow(1.0)
                        .on_press(|st: &mut AppState| st.add_pin_on_selected(""))
                        .child(text("Pin face").font(META_STRONG).color(p.text)),
                )
                .child(
                    quiet_button("face_card_code", p)
                        .grow(1.0)
                        .h(27.0)
                        .center()
                        .on_press(|st: &mut AppState| st.set_tab(Tab::Code))
                        .child(text("Show in code").font(META_STRONG).color(p.text_muted)),
                ),
        );
    floating(sheet, p)
}

/// Previews the winner and hands its command to the agent; the file stays as it is.
fn copy_best_solve(s: &mut AppState) {
    let Some(best) = s.solve_report.as_ref().map(|r| r.best_param_map.clone()) else {
        return;
    };
    for (name, value) in best {
        s.overrides.insert(name, value);
    }
    s.rebuild_geometry();
    s.copy_agent_set_command();
}

/// What the solver found, under the button that started it. Narrow and low, because the model it
/// is about stands right behind it.
pub(super) fn solve_pareto_card(s: &AppState, p: &Palette) -> Option<El> {
    const W: f32 = 284.0;
    const PAD: f32 = 12.0;
    const PLOT_H: f32 = 72.0;
    let rep = s.solve_report.as_ref()?;
    let sev = if rep.converged {
        Severity::Pass
    } else {
        Severity::Warn
    };
    let inner = W - PAD * 2.0;

    let rules = &rep.best.constraints;
    let passed = rules.iter().filter(|c| c.passed).count();
    let mut tally = format!("{passed}/{} rules", rules.len());
    if rep.constraints_fixed > 0 {
        tally += &format!(" · {} fixed", rep.constraints_fixed);
    }
    let outcome = format!(
        "{} · Mass {}",
        if rep.converged {
            "Converged"
        } else {
            "Best effort"
        },
        signed_percent(rep.mass_delta_pct)
    );

    let header = row()
        .w_full()
        .gap(6.0)
        .items_center()
        .child(severity_glyph(sev, 12.0, p))
        .child(
            text("Best design found")
                .font(LABEL)
                .color(p.text)
                .grow(1.0),
        )
        .child(
            text(format!("{} evals", rep.evaluations_used))
                .font(META_NUM)
                .color(p.text_muted),
        )
        .child(
            quiet_button("btn_solve_dismiss", p)
                .size(20.0, 20.0)
                .center()
                .label("Close solve")
                .help("Close, and leave the parameters as they are")
                .on_press(|st: &mut AppState| st.solve_report = None)
                .child(glyph(Glyph::Close, 11.0, p.text_dim)),
        );
    let result = row()
        .w_full()
        .flex_wrap()
        .gaps(2.0, 8.0)
        .items_baseline()
        .justify_between()
        .child(
            text(outcome)
                .font(META_STRONG.features("'tnum' 1"))
                .color(p.text),
        )
        .child(text(tally).font(META_NUM).color(p.text_muted));
    let keep = row()
        .w_full()
        .items_center()
        .justify_between()
        .child(
            text(format!(
                "{:.1} g · SF {:.2}×",
                rep.best.mass_g, rep.best.min_sf
            ))
            .font(MONO_SMALL)
            .color(p.text),
        )
        .child(
            row()
                .gap(6.0)
                .child(
                    soft_button("btn_solve_copy_edit", p)
                        .h(24.0)
                        .px(9.0)
                        .fill(p.accent)
                        .hover_brightness(1.06)
                        .help("Preview the winning values and copy the command for your agent")
                        .on_press(copy_best_solve)
                        .child(text("Copy edit").font(META_STRONG).color(p.on_accent)),
                )
                .child(
                    soft_button("btn_solve_keep_best", p)
                        .h(24.0)
                        .px(9.0)
                        .fill(p.on_panel())
                        .help("Write the winning values into the file yourself")
                        .on_press(AppState::keep_best_solve)
                        .child(text("Keep").font(META_STRONG).color(p.text)),
                ),
        );

    let card = col()
        .key("solve_pareto_card")
        .w(W)
        .px(PAD)
        .pt(7.0)
        .pb(9.0)
        .gap(7.0)
        .radius(p.rounded(1.6))
        .child(col().w_full().gap(3.0).child(header).child(result))
        .child(pareto_plot(rep, inner, PLOT_H, p))
        .child(winning_params(rep, inner, p))
        .child(keep);
    Some(floating_solid(card, p))
}

/// `−22.3%`, with a real minus sign.
fn signed_percent(value: f32) -> String {
    format!("{value:+.1}%").replace('-', "−")
}

/// The winning values as small tags that wrap, so every name stays whole. What the solver moved
/// comes first; a long model keeps its tail in the tooltip.
fn winning_params(rep: &parts_sim::SolveReport, room: f32, p: &Palette) -> El {
    const SHOWN: usize = 6;
    let mut won: Vec<(&str, f32, bool)> = rep
        .best_param_map
        .iter()
        .enumerate()
        .map(|(idx, (name, value))| {
            let before = rep.initial.params.get(idx);
            let moved = before.is_none_or(|was| (was - value).abs() > 5e-3);
            (name.as_str(), *value, moved)
        })
        .collect();
    won.sort_by_key(|&(_, _, moved)| !moved);

    let tag = || {
        row()
            .h(18.0)
            .px(6.0)
            .gap(5.0)
            .items_center()
            .max_w(room)
            .radius(p.rounded(0.7))
            .border(1.0, p.border_strong)
    };
    let mut tags = row()
        .key("solve_params")
        .w_full()
        .flex_wrap()
        .gaps(4.0, 4.0);
    for &(name, value, moved) in won.iter().take(SHOWN) {
        tags = tags.child(
            tag()
                .help(if moved {
                    "Changed by the solver"
                } else {
                    "Unchanged"
                })
                .child(text(name).font(MONO_SMALL).color(p.text_muted))
                .child(text(short_figure(value)).font(MONO_SMALL).color(if moved {
                    p.text
                } else {
                    p.text_muted
                })),
        );
    }
    if won.len() > SHOWN {
        let rest: Vec<String> = won[SHOWN..]
            .iter()
            .map(|(name, value, _)| format!("{name} {}", short_figure(*value)))
            .collect();
        tags = tags.child(
            tag().help(rest.join(", ")).child(
                text(format!("+{} more", rest.len()))
                    .font(META)
                    .color(p.text_muted),
            ),
        );
    }
    tags
}

/// Two decimals at most, and none that say nothing: `22.32`, `6.4`, `55`.
fn short_figure(value: f32) -> String {
    let figure = format!("{value:.2}");
    figure
        .trim_end_matches('0')
        .trim_end_matches('.')
        .to_string()
}

/// Mass against the lowest safety factor: the file as it stands, the front, and the winner.
fn pareto_plot(rep: &parts_sim::SolveReport, w: f32, h: f32, p: &Palette) -> El {
    const PAD_X: f32 = 10.0;
    const PAD_T: f32 = 9.0;
    // The strip under the axis holds its caption.
    const PAD_B: f32 = 18.0;
    const CAPTION: TextStyle = TextStyle::new(10.0, 400.0).features("'tnum' 1");

    let front = &rep.pareto_frontier;
    let ends = [&rep.initial, &rep.best].map(|e| (e.mass_g, e.min_sf));
    let points = || {
        let front = front.iter().map(|pt| (pt.mass_g, pt.min_sf));
        front.chain(ends)
    };
    let span = |values: &mut dyn Iterator<Item = f32>| {
        values.fold((f32::MAX, f32::MIN), |(lo, hi), v| (lo.min(v), hi.max(v)))
    };
    let (light, heavy) = span(&mut points().map(|(mass, _)| mass));
    let (weak, strong) = span(&mut points().map(|(_, sf)| sf));
    let (left, right, base) = (PAD_X, w - PAD_X, h - PAD_B);
    // Marks keep clear of the axes they are read against.
    let (x0, x1, y0, y1) = (left + 7.0, right - 5.0, base - 7.0, PAD_T + 1.0);
    let at = |(mass, sf): (f32, f32)| {
        let across = ((mass - light) / (heavy - light).max(0.5)).clamp(0.0, 1.0);
        let up = ((sf - weak) / (strong - weak).max(0.2)).clamp(0.0, 1.0);
        [x0 + across * (x1 - x0), y0 - up * (y0 - y1)]
    };
    let dot = |shape: Shape, [x, y]: [f32; 2], r: f32, ink: Color| {
        shape.rounded_rect([x - r, y - r, r * 2.0, r * 2.0], r, ink)
    };

    let ground = blend(p.bg, p.panel, 0.55);
    let mut shape = Shape::new().stroke(
        vec![[left, PAD_T], [left, base], [right, base]],
        1.0,
        p.border_strong,
    );
    let line: Vec<[f32; 2]> = front.iter().map(|pt| at((pt.mass_g, pt.min_sf))).collect();
    if line.len() >= 2 {
        shape = shape.stroke(line.clone(), 1.5, p.pass);
    }
    let [x, y] = at(ends[0]);
    shape = shape.rounded_rect([x - 3.0, y - 3.0, 6.0, 6.0], 1.5, p.text_dim);
    for point in line {
        shape = dot(shape, point, 2.5, p.pass);
    }
    // A ring of the ground lifts the winner off the line it sits on.
    let winner = at(ends[1]);
    shape = dot(dot(shape, winner, 5.5, ground), winner, 4.0, p.accent);

    let caption = |words: String| text(words).font(CAPTION).color(p.text_dim);
    el().key("solve_plot")
        .w(w)
        .h(h)
        .radius(p.rounded(0.8))
        .fill(ground)
        .border(1.0, p.border)
        .help(format!(
            "{} trade-offs no other design beats. Large dot: the winner. Square: the file as it was",
            front.len()
        ))
        .child(canvas(shape.view_box(w, h)).size(w, h))
        // Light and strong at once is the corner no design reaches, so the caption is safe there.
        .child(caption("Min SF".to_string()).absolute(left + 5.0, 3.0))
        .child(
            row()
                .absolute(left, h - 15.0)
                .w(right - left)
                .justify_between()
                .child(caption(format!("{light:.1}")))
                .child(caption("Mass (g)".to_string()))
                .child(caption(format!("{heavy:.1}"))),
        )
}

/// What the field on the model came to, for the two solves that have no place on the bench.
pub(super) struct FieldReadout {
    key: &'static str,
    severity: Severity,
    pub(super) figures: String,
    help: String,
    /// The result can be handed to the slicer.
    applies: bool,
}

pub(super) fn field_readout(s: &AppState) -> Option<FieldReadout> {
    let verdict = |passed: bool| {
        if passed {
            Severity::Pass
        } else {
            Severity::Warn
        }
    };
    if s.render_mode() == RenderMode::TopoDensity {
        let rep = s.topo_report.as_ref()?;
        return Some(FieldReadout {
            key: "topo_readout",
            severity: verdict(rep.passed),
            figures: s.topo_summary()?,
            help: format!(
                "Compliance against an even spread of the same material, share of the volume                  kept, and share of it that would need support. {} iterations",
                rep.iterations
            ),
            applies: true,
        });
    }
    if !s.shows_toolpath_fea() {
        return None;
    }
    let res = s.toolpath_fea_report.as_ref()?;
    Some(FieldReadout {
        key: "toolpath_readout",
        severity: verdict(res.passed),
        figures: s.toolpath_fea_summary()?,
        help: format!(
            "Safety factors along the sliced roads. {}",
            if res.seam_initiation_detected {
                "A crack would start at the seam"
            } else {
                "The seam is not the weakest point"
            }
        ),
        applies: false,
    })
}

/// A solve's result under the dock that started it, with the one thing to do next.
pub(super) fn readout_pill(s: &AppState, readout: FieldReadout, room: f32, p: &Palette) -> El {
    const ACTION: &str = "Apply to Build It";
    const APPLIED: &str = "Open in Build It";
    let line = row()
        .gap(7.0)
        .items_center()
        .help(readout.help)
        .child(severity_glyph(readout.severity, 12.0, p))
        .child(
            text(&readout.figures)
                .font(META_STRONG.features("'tnum' 1"))
                .color(p.text),
        );
    let words = sans_width(&readout.figures, META.size) + 19.0;
    let action = readout.applies.then(|| {
        let applied = s.topo_applied;
        soft_button("btn_topo_apply", p)
            .h(24.0)
            .px(9.0)
            .gap(5.0)
            .fill(p.on_panel())
            .help(if applied {
                "Graded infill already follows these load paths"
            } else {
                "Print denser infill along these load paths"
            })
            .on_press(|st: &mut AppState| {
                if !st.topo_applied {
                    st.apply_topo_to_build();
                }
                // Without a load path to follow there is nothing to see over there.
                if st.topo_applied {
                    st.set_tab(Tab::BuildIt);
                }
            })
            .child(
                text(if applied { APPLIED } else { ACTION })
                    .font(META_STRONG)
                    .color(p.text),
            )
    });
    let beside = words + sans_width(ACTION, META.size) + 18.0 + 12.0 + 16.0 <= room;
    let pill = match action {
        Some(action) if beside => row()
            .h(34.0)
            .pl(11.0)
            .pr(5.0)
            .gap(12.0)
            .items_center()
            .child(line)
            .child(action),
        Some(action) => col()
            .pt(9.0)
            .pb(6.0)
            .px(6.0)
            .gap(8.0)
            .child(line.px(5.0))
            .child(action.w_full()),
        None => row().h(30.0).px(11.0).items_center().child(line),
    };
    floating(pill.key(readout.key).radius(p.rounded(1.6)), p)
}
