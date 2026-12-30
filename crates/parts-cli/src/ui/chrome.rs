//! The frame around every tab: the top bar and the status bar.

use super::controls::{
    Glyph, divider, ghost_button, glyph, list_row, menu, pill_button, quiet_button, segmented,
    severity_glyph,
};
use super::overlays::field_readout;
use super::words::selected_face;
use super::{
    BODY, Frame, LABEL, META, META_NUM, META_STRONG, MONO_SMALL, STATUS_BAR_H, TITLE, TOP_BAR_H,
};
use crate::state::{AppState, Tab};
use crate::theme::Palette;
use parts_proof::Severity;
use rune::{El, Shape, canvas, el, row, text};

pub(super) const MODEL_SWITCHER: &str = "model_switcher";

/// Where [`AppState::switch_model`] keeps the file someone opened, between the samples.
const OPENED_FILE: usize = 7;

/// The samples that ship with the studio: the number [`AppState::switch_model`] knows each by, its
/// name, and its file.
const SAMPLES: [(usize, &str, &str); 10] = [
    (0, "608-2RS Bearing Block", "bearing-block.parts"),
    (1, "PETG Desk Cable Clip", "cable-clip.parts"),
    (2, "ESP32 Sensor Enclosure", "electronics-enclosure.parts"),
    (3, "Geared Compliant Latch", "geared-latch.parts"),
    (4, "Precision CNC Servo Bracket", "servo-bracket.parts"),
    (5, "Forced-Air Robotic Actuator Pod", "actuator-pod.parts"),
    (6, "Rover Joint Actuator v3", "rover-actuator.parts"),
    (8, "Quad Drone Pod v4", "quad-drone-pod.parts"),
    (9, "EV Battery Module v6", "ev-battery-module.parts"),
    (10, "Field Synth v7", "field-synth.parts"),
];

pub(super) fn top_bar(s: &AppState, p: &Palette, frame: Frame) -> El {
    // Both sides take an equal share so the tabs stay centred whatever the title's length.
    let left = row()
        .w(0.0)
        .grow(1.0)
        .min_w(0.0)
        .gap(if frame.compact { 8.0 } else { 10.0 })
        .items_center()
        .child(brand_mark(p))
        .child(text("parts").font(TITLE).color(p.text))
        .child(divider(p))
        .child(model_switcher(s, p));

    let mut tabs = segmented("tab_strip", p);
    for (idx, tab) in Tab::ALL.into_iter().enumerate() {
        let active = s.tab == tab;
        tabs = tabs.child(
            pill_button(format!("tab_{}", tab.label()), active, p)
                .h(25.0)
                .px(14.0)
                .label(tab.label())
                .help(format!("{} ({})", tab.label(), idx + 1))
                .on_press(move |st: &mut AppState| st.set_tab(tab))
                .child(text(tab.label()).font(LABEL).color(if active {
                    p.text
                } else {
                    p.text_muted
                })),
        );
    }

    let mut theme = quiet_button("theme_cycle_pill", p)
        .h(26.0)
        .px(8.0)
        .gap(7.0)
        .label(format!("Theme: {}", p.name))
        .help(format!("{} theme. Switch (T)", p.name))
        .on_press(|st: &mut AppState| st.cycle_theme())
        .child(theme_swatch(p));
    if !frame.compact {
        theme = theme.child(text(&p.name).font(META).color(p.text_dim));
    }
    let right = row()
        .w(0.0)
        .grow(1.0)
        .min_w(0.0)
        .gap(6.0)
        .items_center()
        .justify_end()
        .child(proof_pill(s, p))
        .child(copy_for_agent(s, p))
        .child(theme.mr(-8.0));

    row()
        .key("top_bar")
        .w_full()
        .h(TOP_BAR_H)
        .px(16.0)
        .gap(if frame.compact { 8.0 } else { 12.0 })
        .items_center()
        .fill(p.sidebar)
        .child(left)
        .child(tabs)
        .child(right)
}

/// Which model is on the desk, and the way to another one.
fn model_switcher(s: &AppState, p: &Palette) -> El {
    let open = s.model_menu_open;
    let pill = quiet_button(MODEL_SWITCHER, p)
        .h(26.0)
        .px(8.0)
        .ml(-6.0)
        .gap(6.0)
        .min_w(0.0)
        .shrink()
        .label(format!("Model: {}", s.doc.title))
        .help(s.display_filename())
        .on_press(|st: &mut AppState| {
            let open = !st.model_menu_open;
            st.close_menus();
            st.model_menu_open = open;
        })
        .child(
            text(&s.doc.title)
                .font(BODY)
                .color(if open { p.text } else { p.text_muted })
                .truncate()
                .shrink(),
        )
        .child(glyph(Glyph::ChevronDown, 11.0, p.text_dim));
    if open {
        pill.fill(p.text.alpha(0.06))
    } else {
        pill
    }
}

/// The samples and the opened file, one line each: its name, and what it is called on disk.
pub(super) fn model_menu(s: &AppState, p: &Palette, frame: Frame) -> El {
    let mut models: Vec<(usize, String, String)> = SAMPLES
        .iter()
        .map(|(idx, title, file)| (*idx, title.to_string(), file.to_string()))
        .collect();
    if let Some(path) = &s.external_path {
        let name = path.file_name().and_then(|n| n.to_str());
        models.push((
            OPENED_FILE,
            name.unwrap_or("model.parts").to_string(),
            "Opened file".to_string(),
        ));
    }
    let width = if frame.compact { 384.0 } else { 400.0 };
    let mut list = menu("model_menu", MODEL_SWITCHER, width, p);
    for (idx, title, file) in models {
        let active = s.active_sample == idx;
        list = list.child(
            list_row(format!("model_pick_{idx}"), active, p)
                .h(30.0)
                .on_press(move |st: &mut AppState| st.switch_model(idx))
                .child(
                    text(title)
                        .font(LABEL)
                        .color(if active { p.text } else { p.text_muted })
                        .truncate_middle()
                        .min_w(0.0)
                        .shrink(),
                )
                .child(el().grow(1.0))
                .child(text(file).font(META).color(p.text_muted)),
        );
    }
    list
}

/// The hand-off: everything this review found, as one brief to paste into a coding agent. The
/// button keeps its width while it confirms, so nothing beside it moves.
fn copy_for_agent(s: &AppState, p: &Palette) -> El {
    let copied = s
        .status_toast
        .as_deref()
        .is_some_and(|toast| toast.starts_with("Copied review brief"));
    let (icon, words, ink) = if copied {
        (Glyph::Check, "Copied", p.text)
    } else {
        (Glyph::Copy, "Copy for agent", p.text_muted)
    };
    ghost_button("copy_for_agent", p)
        .w(119.0)
        .justify_center()
        .label("Copy for agent")
        .help("Copy a review brief for your coding agent: pins, checks, measurement and previews")
        .on_press(|st: &mut AppState| {
            st.copy_agent_review_brief();
        })
        .child(glyph(icon, 12.0, ink))
        .child(text(words).font(META_STRONG).color(ink))
}

/// A bore in a block: the smallest drawing of what this tool looks at.
fn brand_mark(p: &Palette) -> El {
    let mut mark = Shape::new().rounded_rect([0.0, 0.0, 16.0, 16.0], p.rounded(0.65), p.text);
    mark = mark.rounded_rect([4.0, 4.0, 8.0, 8.0], 4.0, p.sidebar);
    canvas(mark.view_box(16.0, 16.0)).size(16.0, 16.0)
}

fn theme_swatch(p: &Palette) -> El {
    let shape = Shape::new()
        .rounded_rect([0.0, 0.0, 12.0, 12.0], 6.0, p.border_strong)
        .rounded_rect([1.0, 1.0, 10.0, 10.0], 5.0, p.bg)
        .rounded_rect([3.5, 3.5, 5.0, 5.0], 2.5, p.accent);
    canvas(shape.view_box(12.0, 12.0)).size(12.0, 12.0)
}

fn proof_pill(s: &AppState, p: &Palette) -> El {
    let total = s.proof.checks.len();
    let pill = quiet_button("proof_status_pill", p)
        .h(26.0)
        .px(9.0)
        .gap(6.0)
        .on_press(|st: &mut AppState| st.set_tab(Tab::TryIt))
        .help("Open the proof audit");

    // The checks still describe the last exact solid, so they are no verdict on this one.
    if s.v6_drag_pending() {
        return pill
            .child(el().size(6.0, 6.0).radius(3.0).fill(p.accent))
            .child(text("Previewing…").font(META_STRONG).color(p.text_muted));
    }
    if s.proof.fail_count > 0 {
        return pill
            .fill(p.fail_soft)
            .child(glyph(Glyph::Fail, 13.0, p.fail))
            .child(
                text(format!("{} of {total} failed", s.proof.fail_count))
                    .font(META_STRONG)
                    .color(p.text),
            );
    }

    let worst = if s.proof.warn_count > 0 {
        Severity::Warn
    } else {
        Severity::Pass
    };
    pill.child(severity_glyph(worst, 13.0, p)).child(
        text(format!("{} of {total} checks", s.proof.pass_count))
            .font(META_STRONG)
            .color(p.text),
    )
}

/// The last thing that happened, unless a readout over the model is saying it already.
fn footer_toast(s: &AppState) -> Option<&str> {
    let toast = s.status_toast.as_deref()?;
    let told = s.tab == Tab::View && s.preview_error.as_deref() == Some(toast)
        || s.tab == Tab::TryIt
            && (field_readout(s).is_some_and(|readout| readout.figures == toast)
                || s.solve_summary().is_some_and(|summary| summary == toast));
    (!told).then_some(toast)
}

pub(super) fn status_bar(s: &AppState, p: &Palette, frame: Frame) -> El {
    let previewing = s.has_unsaved_edits();
    let live = if s.source_error.is_some() {
        p.fail
    } else if previewing {
        p.accent
    } else {
        p.pass
    };
    let source = if s.doc.source_path.is_some() {
        format!("Following {}", s.display_filename())
    } else {
        format!("Built-in {}", s.display_filename())
    };
    // A watertight solid is the normal case and already a check; only the exceptions show here.
    let solid = if s.mesh.vertices.is_empty() {
        Some(("No solid", p.text_dim))
    } else if !s.mesh.watertight {
        Some(("Open mesh", p.warn))
    } else {
        None
    };

    let mut left = row()
        .gap(14.0)
        .items_center()
        .shrink()
        .min_w(0.0)
        .child(
            row()
                .gap(7.0)
                .items_center()
                .child(el().size(5.0, 5.0).radius(2.5).fill(live))
                .child(text(source).font(META).color(p.text_muted)),
        )
        .child(
            text(format!("Rebuilt in {:.0} ms", s.rebuild_ms.max(1.0)))
                .font(META_NUM)
                .color(p.text_dim),
        );
    // The tray says this on the View tab. Elsewhere nothing else tells a preview from the file.
    if previewing && s.tab != Tab::View {
        left = left.child(
            text(if frame.compact {
                "Previewing edits"
            } else {
                "Previewing edits that are not in the file"
            })
            .font(META)
            .color(p.accent_ink),
        );
    }
    // The ghost says this on the View tab. A camera in use is never left unsaid.
    if s.hand_enabled && s.tab != Tab::View {
        left = left.child(
            text("Hand control on (H)")
                .key("hand_status")
                .font(META)
                .color(p.text_muted),
        );
    }
    if let Some((label, ink)) = solid {
        left = left.child(text(label).font(META).color(ink));
    }
    if let Some(toast) = footer_toast(s) {
        left = left.child(
            text(toast)
                .font(META_STRONG)
                .color(p.text)
                .truncate()
                .shrink(),
        );
    }

    // The View tab names the selection in its sheet, so its corner shows what is under the
    // pointer; the other tabs show the selection itself.
    let named = if s.tab == Tab::View {
        s.hovered_face.and_then(|id| s.mesh.face_by_id(id))
    } else {
        selected_face(s)
    };
    let right = match named {
        Some(face) => text(&face.path).font(MONO_SMALL).color(p.text_muted),
        None if s.tab == Tab::View => {
            text("Drag to orbit, shift-drag to pan, click a face to inspect")
                .font(META)
                .color(p.text_dim)
        }
        None => el(),
    };

    row()
        .key("status_bar")
        .w_full()
        .h(STATUS_BAR_H)
        .px(16.0)
        .gap(16.0)
        .items_center()
        .justify_between()
        .fill(p.sidebar)
        .border_sides([1.0, 0.0, 0.0, 0.0], p.border)
        .child(left)
        .child(right)
}
