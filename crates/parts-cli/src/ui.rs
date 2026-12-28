//! The review desk: a dark shell framing a lit viewport, and three quiet benches beside it.
//!
//! House rules, so the surface stays calm:
//! - regions separate by tone; a hairline appears only where two regions really meet;
//! - neutral ink does the work. `accent` marks live edits and the `Keep` action, and
//!   `pass`/`warn`/`fail` appear only for real proof results;
//! - sans for everything a person reads, mono with tabular figures for everything they measure
//!   or paste: dimensions, face paths, source and `#CODE!` diagnostics;
//! - measurements are never cut off with an ellipsis: they shorten to their leading quantity or
//!   wrap.

use crate::state::{AppState, CodeDiffBase, CodeDiffLine, DiffLineKind, Tab};
use crate::theme::{Palette, blend};
use parts_fab::SliceSegment;
use parts_geom::{Aabb, DiffTag, FaceMeta, PartKind, SurfaceKind};
use parts_lang::ModelKind;
use parts_proof::{CheckItem, DiagnosticCode, Severity};
use parts_view::{RenderMode, SectionAxis, VIEWPORT_SLOT, ViewPreset};
use rune::{
    Align, Color, Cursor, Cx, Drag, El, FillRule, Key, KeyEvent, LineCap, LineJoin, Path, Phase,
    PointerButton, PointerEvent, ScrollSpec, Shape, Span, SpanBox, StrokeStyle, TextStyle, Tx,
    WheelEvent, canvas, canvas_with, col, el, row, text,
};
use std::collections::HashMap;
use std::ops::Range;

const TITLE: TextStyle = TextStyle::new(13.0, 600.0).tracking(-0.1);
const TITLE_SMALL: TextStyle = TextStyle::new(12.0, 600.0);
const LABEL: TextStyle = TextStyle::new(12.0, 500.0);
const BODY: TextStyle = TextStyle::new(12.0, 400.0);
const META: TextStyle = TextStyle::new(11.0, 400.0);
const META_STRONG: TextStyle = TextStyle::new(11.0, 500.0);
/// Metadata that is mostly a number. Inter's `tnum` also widens hyphens, so prose goes without.
const META_NUM: TextStyle = META.features("'tnum' 1");
const NOTE: TextStyle = TextStyle::new(11.0, 400.0).lh(15.0);
const SECTION: TextStyle = TextStyle::new(10.0, 600.0)
    .tracking(0.75)
    .features("'tnum' 1");
const STAT: TextStyle = TextStyle::new(18.0, 500.0)
    .tracking(-0.3)
    .features("'tnum' 1");
const READOUT: TextStyle = TextStyle::new(24.0, 500.0)
    .tracking(-0.55)
    .features("'tnum' 1");
const MONO: TextStyle = TextStyle::new(11.0, 400.0).mono().features("'tnum' 1");
const MONO_SMALL: TextStyle = TextStyle::new(10.5, 400.0).mono().features("'tnum' 1");
const CODE_LINE_H: f32 = 21.0;
const CODE: TextStyle = TextStyle::new(11.5, 400.0).mono().lh(CODE_LINE_H);
/// Where diff text starts, after two line-number columns and the sign.
const DIFF_TEXT_X: f32 = 94.0;

const TOP_BAR_H: f32 = 42.0;
const STATUS_BAR_H: f32 = 26.0;
/// Advance of one monospace character as a fraction of its size, for fit decisions made before
/// layout. The usual UI monos (JetBrains Mono, Cascadia, SF Mono, DejaVu) are all 0.59–0.62.
const MONO_ADVANCE: f32 = 0.61;
/// Average advance of proportional UI text, same purpose.
const SANS_ADVANCE: f32 = 0.55;

/// Window-derived sizes for this frame.
#[derive(Clone, Copy)]
struct Frame {
    width: f32,
    height: f32,
    sidebar: f32,
    /// Small windows drop secondary table columns instead of squeezing every one of them.
    compact: bool,
}

impl Frame {
    fn new(width: f32, height: f32) -> Self {
        let compact = width < 1160.0;
        Self {
            width,
            height,
            sidebar: if compact { 232.0 } else { 252.0 },
            compact,
        }
    }

    fn content_w(self) -> f32 {
        (self.width - self.sidebar).max(320.0)
    }

    /// Width share of the face directory in the Code tab.
    fn directory_share(self) -> f32 {
        if self.compact { 0.36 } else { 0.42 }
    }

    fn content_h(self) -> f32 {
        (self.height - TOP_BAR_H - STATUS_BAR_H).max(320.0)
    }
}

pub fn handle_key(s: &mut AppState, ev: &KeyEvent, _tx: &mut Tx) -> bool {
    if ev.mods.cmd || ev.mods.ctrl || ev.mods.alt {
        return false;
    }
    match &ev.key {
        Key::Escape => {
            if s.selected_face.is_some() {
                s.select_face(None);
                return true;
            }
            false
        }
        Key::Text(ch) => match ch.as_str() {
            "1" => {
                s.tab = Tab::View;
                true
            }
            "2" => {
                s.tab = Tab::Code;
                true
            }
            "3" => {
                s.tab = Tab::TryIt;
                true
            }
            "4" => {
                s.tab = Tab::BuildIt;
                true
            }
            " " => {
                s.toggle_explode();
                true
            }
            "x" | "X" => {
                s.cycle_section();
                true
            }
            "d" | "D" => {
                let next = if s.render_mode() == RenderMode::DfmOverhang {
                    RenderMode::Shaded
                } else {
                    RenderMode::DfmOverhang
                };
                s.set_render_mode(next);
                true
            }
            "c" | "C" if s.tab == Tab::Code => {
                s.toggle_code_diff();
                true
            }
            "c" | "C" => {
                let next = if s.render_mode() == RenderMode::SpatialDiff {
                    RenderMode::Shaded
                } else {
                    RenderMode::SpatialDiff
                };
                s.set_render_mode(next);
                true
            }
            "t" | "T" => {
                s.cycle_theme();
                true
            }
            "r" | "R" => {
                s.set_view_preset(ViewPreset::Iso);
                true
            }
            _ => false,
        },
        _ => false,
    }
}

pub fn view(s: &AppState, cx: &mut Cx<AppState>) -> El {
    let p = &s.palette;
    let (width, height) = cx.window_size();
    let frame = Frame::new(width, height);
    cx.foreground(p.text);
    cx.press_cursor(Cursor::Pointer);
    cx.focus_ring(1.5, 1.0, p.accent);

    let body = match s.tab {
        Tab::View => view_tab(s, p, frame),
        Tab::Code => code_tab(s, p, frame),
        Tab::TryIt => try_it_tab(s, p, frame),
        Tab::BuildIt => build_it_tab(s, p, frame),
    };

    let mut content = col().grow(1.0).min_w(0.0).min_h(0.0).fill(p.bg);
    if let Some(err) = &s.source_error {
        content = content.child(error_strip(s, err, p));
    }
    content = content.child(body);

    col()
        .key("parts_root")
        .w_full()
        .h_full()
        .fill(p.sidebar)
        .child(top_bar(s, p))
        .child(
            row()
                .grow(1.0)
                .min_h(0.0)
                .min_w(0.0)
                .child(sidebar(s, p, frame))
                .child(content),
        )
        .child(status_bar(s, p))
}

/// The source stopped building. The solid on screen is still the last good one, so this says both
/// things at once and stays out of the way of the model.
fn error_strip(s: &AppState, err: &str, p: &Palette) -> El {
    let error = SourceError::read(err);
    let title = match error.line {
        Some(line) => format!("Line {line} does not build"),
        None => "This file does not build".to_string(),
    };
    let shown = if s.mesh.vertices.is_empty() {
        "Nothing to show yet"
    } else {
        "Showing the last good solid"
    };
    let code = error.code.unwrap_or_default();
    let detail = format!("{code} {}", error.message).trim_start().to_string();

    let mut strip = row()
        .key("syntax_error_strip")
        .w_full()
        .px(20.0)
        .py(10.0)
        .gap(10.0)
        .items_start()
        .fill(p.fail_soft)
        .border_sides([0.0, 0.0, 1.0, 0.0], p.fail.alpha(0.28))
        .child(el().pt(1.0).child(glyph(Glyph::Fail, 14.0, p.fail)))
        .child(
            col()
                .grow(1.0)
                .w(0.0)
                .min_w(0.0)
                .gap(3.0)
                .child(
                    row()
                        .gap(10.0)
                        .items_baseline()
                        .child(text(title).font(TITLE_SMALL).color(p.text))
                        .child(text(shown).font(META).color(p.text_muted)),
                )
                .child(
                    text(detail)
                        .font(MONO.lh(16.0))
                        .color(p.text)
                        .spans(vec![Span::new(0, code.len()).color(p.fail)])
                        .wrap_anywhere(),
                ),
        );
    // The Code tab has the same button in its header.
    if s.doc.source_path.is_some() && s.tab != Tab::Code {
        strip = strip.child(open_editor_button("error_open_editor", true, p));
    }
    strip
}

/// An engine message such as `#UNIT! line 2: missing physical unit`, taken apart.
#[derive(Debug, PartialEq, Eq)]
struct SourceError<'a> {
    code: Option<&'a str>,
    line: Option<usize>,
    message: &'a str,
}

impl<'a> SourceError<'a> {
    fn read(raw: &'a str) -> Self {
        let raw = raw.trim();
        let (code, rest) = match raw.split_once(' ') {
            Some((word, rest)) if word.starts_with('#') && word.ends_with('!') => {
                (Some(word), rest.trim_start())
            }
            _ => (None, raw),
        };
        let numbered = rest
            .strip_prefix("line ")
            .and_then(|tail| tail.split_once(": "))
            .and_then(|(line, message)| Some((line.parse().ok()?, message)));
        match numbered {
            Some((line, message)) => Self {
                code,
                line: Some(line),
                message,
            },
            None => Self {
                code,
                line: None,
                message: rest,
            },
        }
    }
}

// ------------------------------------------------------------------------------------------------
// Shell: top bar, sidebar, status bar
// ------------------------------------------------------------------------------------------------

fn top_bar(s: &AppState, p: &Palette) -> El {
    // Both sides take an equal share so the tabs stay centred whatever the title's length.
    let left = row()
        .w(0.0)
        .grow(1.0)
        .min_w(0.0)
        .gap(10.0)
        .items_center()
        .child(brand_mark(p))
        .child(text("parts").font(TITLE).color(p.text))
        .child(el().w(1.0).h(14.0).fill(p.border_strong))
        .child(
            text(&s.doc.title)
                .font(BODY)
                .color(p.text_muted)
                .truncate()
                .shrink(),
        );

    let mut tabs = segmented("tab_strip", p);
    for (idx, tab) in Tab::ALL.into_iter().enumerate() {
        let active = s.tab == tab;
        tabs = tabs.child(
            pill_button(format!("tab_{}", tab.label()), active, p)
                .h(25.0)
                .px(14.0)
                .label(tab.label())
                .help(format!("{} ({})", tab.label(), idx + 1))
                .on_press(move |st: &mut AppState| st.tab = tab)
                .child(text(tab.label()).font(LABEL).color(if active {
                    p.text
                } else {
                    p.text_muted
                })),
        );
    }

    let right = row()
        .w(0.0)
        .grow(1.0)
        .min_w(0.0)
        .gap(4.0)
        .items_center()
        .justify_end()
        .child(proof_pill(s, p))
        .child(
            quiet_button("theme_cycle_pill", p)
                .h(26.0)
                .px(9.0)
                .gap(7.0)
                .help("Switch theme (T)")
                .on_press(|st: &mut AppState| st.cycle_theme())
                .child(theme_swatch(p))
                .child(text(&p.name).font(META_STRONG).color(p.text_muted)),
        );

    row()
        .key("top_bar")
        .w_full()
        .h(TOP_BAR_H)
        .px(16.0)
        .gap(12.0)
        .items_center()
        .fill(p.sidebar)
        .child(left)
        .child(tabs)
        .child(right)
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
        .on_press(|st: &mut AppState| st.tab = Tab::TryIt)
        .help("Open the proof audit");

    if s.proof.fail_count > 0 {
        let code = s
            .proof
            .checks
            .iter()
            .find(|c| c.severity == Severity::Fail)
            .map_or("#FAIL!", |c| c.code.as_str());
        return pill
            .fill(p.fail_soft)
            .child(glyph(Glyph::Fail, 13.0, p.fail))
            .child(text(code).font(MONO).color(p.fail))
            .child(
                text(format!("{} failed", s.proof.fail_count))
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

fn sidebar(s: &AppState, p: &Palette, frame: Frame) -> El {
    let body = col()
        .key("sidebar_scroll")
        .grow(1.0)
        .min_h(0.0)
        .w_full()
        .scroll(ScrollSpec::default())
        .scroll_edge_fade(18.0)
        .px(8.0)
        .pt(6.0)
        .pb(8.0)
        .gap(12.0)
        .child(models_section(s, p))
        .child(parts_section(s, p))
        .child(checks_section(s, p, frame))
        .child(pins_section(s, p));

    col()
        .key("left_sidebar")
        .w(frame.sidebar)
        .h_full()
        .min_h(0.0)
        .fill(p.sidebar)
        .child(body)
        .child(calibration_footer(s, p))
}

fn models_section(s: &AppState, p: &Palette) -> El {
    let mut models = vec![
        (
            "608-2RS Bearing Block".to_string(),
            "bearing-block.parts".to_string(),
        ),
        (
            "PETG Desk Cable Clip".to_string(),
            "cable-clip.parts".to_string(),
        ),
        (
            "ESP32 Sensor Enclosure".to_string(),
            "electronics-enclosure.parts".to_string(),
        ),
    ];
    if let Some(ext) = &s.external_path {
        let name = ext
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("model.parts");
        models.push((name.to_string(), "Opened file".to_string()));
    }

    let mut sec = col().gap(1.0).child(section_label("Models", None, p));
    for (idx, (title, file)) in models.into_iter().enumerate() {
        let active = s.active_sample == idx;
        sec = sec.child(
            list_row(format!("model_pick_{idx}"), active, p)
                .py(4.0)
                .on_press(move |st: &mut AppState| st.switch_model(idx))
                .child(
                    col()
                        .grow(1.0)
                        .min_w(0.0)
                        .gap(1.0)
                        .child(
                            text(title)
                                .font(LABEL)
                                .color(if active { p.text } else { p.text_muted })
                                .truncate_middle(),
                        )
                        .child(text(file).font(META).color(p.text_dim).truncate_middle()),
                ),
        );
    }
    sec
}

fn parts_section(s: &AppState, p: &Palette) -> El {
    let mut sec = col().gap(1.0).child(
        section_label("Parts", Some(format!("{:.1} g", s.mesh.total_mass_g)), p)
            .help("Solid mass, before infill"),
    );
    if s.mesh.parts.is_empty() {
        return sec.child(empty_note("No solid loaded", p));
    }
    for members in part_rows(s) {
        let first = &s.mesh.parts[members[0]];
        let hidden = members.iter().all(|&i| s.is_part_hidden(i));
        let kind = match (&first.kind, hidden) {
            (_, true) => "Hidden",
            (PartKind::Printed, _) => "Print",
            (PartKind::Bought { .. }, _) => "Buy",
        };
        let ink = if hidden { p.text_dim } else { p.text };
        let count = members.len();
        let mass: f32 = members.iter().map(|&i| s.mesh.parts[i].mass_g).sum();
        let verb = if hidden { "Show" } else { "Hide" };

        let mut name = row().grow(1.0).min_w(0.0).gap(6.0).items_baseline().child(
            text(part_row_name(s, &members))
                .font(BODY)
                .color(ink)
                .truncate_middle()
                .shrink(),
        );
        if count > 1 {
            name = name.child(text(format!("×{count}")).font(META_NUM).color(p.text_dim));
        }
        sec = sec.child(
            list_row(format!("part_row_{}", members[0]), false, p)
                .h(22.0)
                .help(if count > 1 {
                    format!("{verb} all {count}: {}", first.label)
                } else {
                    format!("{verb} part")
                })
                .child(part_dot(first.color, hidden, p))
                .child(
                    row()
                        .grow(1.0)
                        .min_w(0.0)
                        .gap(8.0)
                        .items_baseline()
                        .child(name)
                        .child(text(kind).font(META).color(p.text_dim))
                        .child(
                            text(format!("{mass:.1} g"))
                                .w(46.0)
                                .align(Align::End)
                                .font(MONO_SMALL)
                                .color(p.text_muted),
                        ),
                )
                .on_press(move |st: &mut AppState| st.toggle_parts_visibility(&members)),
        );
    }
    sec
}

/// Part indices, one entry per sidebar row: identical bought hardware shares a row, because four
/// of the same screw are one line on the bill of materials and one decision in the viewport.
fn part_rows(s: &AppState) -> Vec<Vec<usize>> {
    let mut rows: Vec<Vec<usize>> = Vec::new();
    let mut by_sku: HashMap<&str, usize> = HashMap::new();
    for (idx, part) in s.mesh.parts.iter().enumerate() {
        if let PartKind::Bought { sku } = &part.kind {
            if let Some(&at) = by_sku.get(sku.as_str()) {
                rows[at].push(idx);
                continue;
            }
            by_sku.insert(sku, rows.len());
        }
        rows.push(vec![idx]);
    }
    rows
}

/// A lone part keeps its own name; a group takes the name its `buy` line declares.
fn part_row_name(s: &AppState, members: &[usize]) -> String {
    let first = &s.mesh.parts[members[0]];
    let PartKind::Bought { sku } = &first.kind else {
        return first.name.clone();
    };
    if members.len() == 1 {
        return first.name.clone();
    }
    let mut declared = s.doc.bought.iter().filter(|b| b.sku == *sku);
    match (declared.next(), declared.next()) {
        (Some(only), None) => only.name.clone(),
        _ => first.label.clone(),
    }
}

fn part_dot(color: [f32; 3], hidden: bool, p: &Palette) -> El {
    let dot = el().size(8.0, 8.0).radius(4.0);
    if hidden {
        dot.border(1.0, p.border_strong)
    } else {
        dot.fill(rgb_f32_to_color(color))
            .border(1.0, p.text.alpha(0.18))
    }
}

fn checks_section(s: &AppState, p: &Palette, frame: Frame) -> El {
    let mut sec = col().gap(1.0).child(section_label(
        "Checks",
        Some(format!(
            "{} of {}",
            s.proof.pass_count,
            s.proof.checks.len()
        )),
        p,
    ));
    if s.proof.checks.is_empty() {
        return sec.child(empty_note("No checks for this file", p));
    }

    // Room for label + value inside one row, after paddings, glyph and gaps.
    let budget = frame.sidebar - 16.0 - 16.0 - 13.0 - 8.0 - 8.0;
    for (idx, chk) in s.proof.checks.iter().enumerate() {
        let passed = chk.severity == Severity::Pass;
        let label = check_label(chk, &s.proof.checks);
        let label_w = label.chars().count() as f32 * LABEL.size * SANS_ADVANCE;
        let value = fit_measure(&chk.measured, MONO_SMALL.size, budget - label_w);
        let face = chk.face.clone();

        let mut lines = col().grow(1.0).min_w(0.0).gap(1.0).child(
            row()
                .w_full()
                .gap(8.0)
                .items_baseline()
                .justify_between()
                .child(
                    text(label)
                        .font(if passed { BODY } else { LABEL })
                        .color(if passed { p.text_muted } else { p.text }),
                )
                .child(text(value).font(MONO_SMALL).color(if passed {
                    p.text_muted
                } else {
                    p.text
                })),
        );
        if !passed {
            // Only a result that needs attention spends a second line, and shows its code.
            lines = lines.child(
                row()
                    .w_full()
                    .gap(8.0)
                    .items_center()
                    .justify_between()
                    .child(
                        text(chk.code.as_str())
                            .font(MONO_SMALL)
                            .color(severity_color(chk.severity, p)),
                    )
                    .child(
                        text(typographic(&chk.limit))
                            .font(MONO_SMALL)
                            .color(p.text_dim),
                    ),
            );
        }

        sec = sec.child(
            list_row(format!("check_row_{idx}"), false, p)
                .py(if passed { 3.5 } else { 4.0 })
                .items_start()
                .help(chk.title.clone())
                .on_press(move |st: &mut AppState| match &face {
                    Some(face) => {
                        st.select_face_by_path(face);
                        if matches!(st.tab, Tab::Code | Tab::BuildIt) {
                            st.tab = Tab::View;
                        }
                    }
                    None => st.tab = Tab::TryIt,
                })
                .child(el().pt(1.0).child(severity_glyph(chk.severity, 13.0, p)))
                .child(lines),
        );
    }
    sec
}

fn pins_section(s: &AppState, p: &Palette) -> El {
    let mut header = row()
        .w_full()
        .h(22.0)
        .pl(8.0)
        .pr(4.0)
        .items_center()
        .justify_between()
        .child(section_text("Pins", p));
    if s.selected_face.is_some() {
        header = header.child(
            quiet_button("sidebar_add_pin_btn", p)
                .size(20.0, 20.0)
                .center()
                .label("Pin selected face")
                .help("Pin selected face")
                .on_press(|st: &mut AppState| st.add_pin_on_selected(""))
                .child(glyph(Glyph::Plus, 12.0, p.text_muted)),
        );
    }

    let mut sec = col().gap(1.0).child(header);
    if s.sidecar.pins.is_empty() {
        return sec.child(empty_note(
            "Select a face in the viewport to pin a note to it.",
            p,
        ));
    }
    let selected_path = selected_face(s).map(|f| f.path.as_str());
    for (idx, pin) in s.sidecar.pins.iter().enumerate() {
        let face = pin.face.clone();
        let selected = selected_path == Some(pin.face.as_str());
        sec = sec.child(
            list_row(format!("pin_row_{idx}"), selected, p)
                .py(4.0)
                .items_start()
                .on_press(move |st: &mut AppState| {
                    st.select_face_by_path(&face);
                    st.tab = Tab::View;
                })
                .child(pin_badge(idx + 1, 16.0, selected, pin.resolved, p))
                .child(
                    col()
                        .grow(1.0)
                        .min_w(0.0)
                        .gap(2.0)
                        .child(
                            text(&pin.face)
                                .font(MONO)
                                .color(if pin.resolved { p.text_dim } else { p.text })
                                .wrap_anywhere(),
                        )
                        .child(
                            text(&pin.text)
                                .font(NOTE)
                                .color(if pin.resolved {
                                    p.text_dim
                                } else {
                                    p.text_muted
                                })
                                .wrap(),
                        ),
                ),
        );
    }
    sec
}

fn pin_badge(number: usize, size: f32, selected: bool, resolved: bool, p: &Palette) -> El {
    let badge = el().size(size, size).radius(size * 0.5).center();
    if resolved {
        return badge
            .fill(p.pass_soft)
            .child(glyph(Glyph::Check, size * 0.75, p.pass));
    }
    let (fill, ink) = if selected {
        (p.text, p.sidebar)
    } else {
        (p.raised, p.text)
    };
    badge.fill(fill).child(
        text(number.to_string())
            .font(TextStyle::new(size * 0.62, 600.0).features("'tnum' 1"))
            .color(ink),
    )
}

fn calibration_footer(s: &AppState, p: &Palette) -> El {
    col()
        .key("calibration_card")
        .w_full()
        .px(16.0)
        .pt(10.0)
        .pb(12.0)
        .gap(2.0)
        .border_sides([1.0, 0.0, 0.0, 0.0], p.border)
        .child(text(&s.cal.name).font(META_STRONG).color(p.text_muted))
        .child(
            text(format!(
                "XY −{:.2} mm · cal {}",
                s.cal.xy_hole_shrink_mm,
                pretty_date(&s.cal.calibrated_date)
            ))
            .font(META)
            .color(p.text_dim),
        )
}

fn status_bar(s: &AppState, p: &Palette) -> El {
    let live = if s.source_error.is_some() {
        p.fail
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
    if let Some((label, ink)) = solid {
        left = left.child(text(label).font(META).color(ink));
    }
    if let Some(toast) = &s.status_toast {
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

// ------------------------------------------------------------------------------------------------
// View: the lit stage, its floating controls, and the parameter rail
// ------------------------------------------------------------------------------------------------

fn view_tab(s: &AppState, p: &Palette, frame: Frame) -> El {
    col()
        .key("tab_body_view")
        .grow(1.0)
        .min_h(0.0)
        .min_w(0.0)
        .child(
            viewport_stage(s, p, frame, true)
                .child(tool_dock(s, p))
                .child(camera_dock(p)),
        )
        .child(params_rail(s, p, frame))
}

fn tool_dock(s: &AppState, p: &Palette) -> El {
    let mode = s.render_mode();
    let axis = s.section_axis();
    let modes = [
        ("mode_shaded", "Shaded", RenderMode::Shaded, "Material view"),
        (
            "mode_dfm",
            "Overhang",
            RenderMode::DfmOverhang,
            "Printability heatmap (D)",
        ),
        (
            "mode_diff",
            "Changes",
            RenderMode::SpatialDiff,
            "Changes since the kept file (C)",
        ),
    ];

    let mut dock = hud(p)
        .key("viewport_toolbar")
        .pin(Some(14.0), Some(14.0), None, None);
    for (key, label, target, help) in modes {
        let active = mode == target;
        dock = dock.child(
            hud_button(key, active, p)
                .px(10.0)
                .help(help)
                .on_press(move |st: &mut AppState| st.set_render_mode(target))
                .child(text(label).font(META_STRONG).color(if active {
                    p.text
                } else {
                    p.text_muted
                })),
        );
    }
    dock = dock.child(el().w(1.0).h(14.0).mx(4.0).fill(p.border_strong));

    let section_note = match axis {
        SectionAxis::None => None,
        SectionAxis::X => Some("X"),
        SectionAxis::Y => Some("Y"),
        SectionAxis::Z => Some("Z"),
    }
    .map(|a| {
        let frac = s.viewport.lock().map_or(0.52, |vp| vp.section_frac);
        format!("{a} {:.0}%", frac * 100.0)
    });

    dock.child(hud_toggle(
        "toggle_explode",
        Glyph::Explode,
        "Explode (Space)",
        s.explode_amount() > 0.01,
        None,
        p,
        AppState::toggle_explode,
    ))
    .child(hud_toggle(
        "toggle_section",
        Glyph::Section,
        "Section: off, X, Y, Z (X)",
        axis != SectionAxis::None,
        section_note,
        p,
        AppState::cycle_section,
    ))
    .child(hud_toggle(
        "toggle_edges",
        Glyph::Edges,
        "Edges",
        s.show_edges(),
        None,
        p,
        AppState::toggle_edges,
    ))
    .child(hud_toggle(
        "toggle_grid",
        Glyph::Grid,
        "Plate grid",
        s.show_grid(),
        None,
        p,
        AppState::toggle_grid,
    ))
}

fn hud_toggle(
    key: &'static str,
    icon: Glyph,
    help: &'static str,
    active: bool,
    note: Option<String>,
    p: &Palette,
    action: impl Fn(&mut AppState) + 'static,
) -> El {
    let ink = if active { p.text } else { p.text_dim };
    let mut btn = hud_button(key, active, p)
        .px(6.0)
        .gap(6.0)
        .label(help)
        .help(help)
        .on_press(move |st: &mut AppState| action(st))
        .child(glyph(icon, 14.0, ink));
    if let Some(note) = note {
        btn = btn.child(text(note).font(META_STRONG).color(p.text));
    }
    btn
}

fn camera_dock(p: &Palette) -> El {
    let presets = [
        ("cam_iso", "Iso", ViewPreset::Iso),
        ("cam_front", "Front", ViewPreset::Front),
        ("cam_right", "Right", ViewPreset::Right),
        ("cam_top", "Top", ViewPreset::Top),
    ];
    let mut dock = hud(p)
        .key("camera_dock")
        .pin(None, None, Some(14.0), Some(14.0));
    for (key, label, preset) in presets {
        dock = dock.child(
            hud_button(key, false, p)
                .px(9.0)
                .on_press(move |st: &mut AppState| st.set_view_preset(preset))
                .child(text(label).font(META_STRONG).color(p.text_muted)),
        );
    }
    dock
}

/// The shared 3D viewport. `inspect` adds what only the View tab needs: pins and the face sheet.
fn viewport_stage(s: &AppState, p: &Palette, frame: Frame, inspect: bool) -> El {
    let surface = rune::effect(VIEWPORT_SLOT)
        .key("cad_viewport")
        .w_full()
        .h_full()
        .cursor(Cursor::Grab)
        .pointer_buttons([PointerButton::Secondary, PointerButton::Middle])
        .on_layout(|st: &mut AppState, rect: [f32; 4]| st.set_viewport_rect(rect))
        .on_drag(
            |st: &mut AppState, d: &mut Drag, tx: &mut Tx| match d.phase {
                Phase::Down => st.drag_last = [d.x, d.y],
                Phase::Move => {
                    let dx = d.x - st.drag_last[0];
                    let dy = d.y - st.drag_last[1];
                    st.drag_last = [d.x, d.y];
                    let pan = matches!(
                        tx.button(),
                        PointerButton::Secondary | PointerButton::Middle
                    ) || d.press_mods.shift;
                    if pan {
                        st.pan_viewport(dx, dy);
                    } else {
                        st.orbit_viewport(dx, dy);
                    }
                }
                Phase::Up => {
                    if !d.cancelled()
                        && tx.button() == PointerButton::Primary
                        && d.dx.hypot(d.dy) <= 4.0
                    {
                        st.pick_at_local(d.x, d.y, d.w, d.h, true);
                    }
                }
            },
        )
        .on_wheel(|st: &mut AppState, w: WheelEvent, _tx: &mut Tx| {
            let delta = w.unrouted_dy.unwrap_or(w.dy);
            st.zoom_viewport((1.0 + delta * 0.0022).clamp(0.75, 1.35));
            true
        })
        .on_pointer_move_local(|st: &mut AppState, pt: PointerEvent, _tx: &mut Tx| {
            if !pt.pressing {
                st.pick_at_local(pt.x, pt.y, pt.w, pt.h, false);
            }
        });

    let mut stage = el()
        .key("cad_viewport_stage")
        .grow(1.0)
        .min_h(0.0)
        .min_w(0.0)
        .w_full()
        .h_full()
        .clip_rounded(0.0)
        .child(surface);

    if let Some(legend) = mode_legend(s, p, frame, inspect) {
        stage = stage.child(legend);
    }
    if !inspect {
        return stage;
    }

    for marker in pin_markers(s, p) {
        stage = stage.child(marker);
    }
    if let Some(face) = selected_face(s) {
        stage = stage.child(face_sheet(s, face, p));
    }
    stage
}

fn pin_markers(s: &AppState, p: &Palette) -> Vec<El> {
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
        out.push(
            pin_badge(idx + 1, SIZE, selected, pin.resolved, p)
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
fn mode_legend(s: &AppState, p: &Palette, frame: Frame, inspect: bool) -> Option<El> {
    let neutral = if p.is_dark {
        Color::srgb_u8(132, 134, 137)
    } else {
        Color::srgb_u8(180, 183, 188)
    };
    let red = Color::srgb_u8(239, 68, 68);
    let amber = Color::srgb_u8(245, 158, 11);
    let mode = s.render_mode();
    let entries: &[(&str, Color)] = match mode {
        RenderMode::Shaded => return None,
        RenderMode::DfmOverhang => &[("Under 30°", neutral), ("30–48°", amber), ("Over 48°", red)],
        RenderMode::SpatialDiff => &[
            ("Unchanged", neutral),
            ("Added", Color::srgb_u8(34, 197, 94)),
            ("Removed", red),
            ("Shifted", amber),
        ],
    };
    let mut keys = row().gap(14.0).items_center();
    for (label, color) in entries {
        keys = keys.child(
            row()
                .gap(6.0)
                .items_center()
                .child(el().size(8.0, 8.0).radius(p.rounded(0.35)).fill(*color))
                .child(text(*label).font(META_STRONG).color(p.text_muted)),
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
            .child(el().w(1.0).h(14.0).fill(p.border_strong))
            .child(figures),
        None => row().h(30.0).px(12.0).items_center().child(keys),
    }
    .key("mode_legend")
    .radius(p.rounded(1.5));
    Some(
        row()
            .key("mode_legend_dock")
            .pin(Some(0.0), None, Some(0.0), Some(14.0))
            .justify_center()
            .hover_passes_below()
            .wheel_passes_below()
            .child(floating(legend, p)),
    )
}

/// The measured change in a few words: `IoU 93.7% · 2 bores shifted`.
fn change_figures(s: &AppState) -> String {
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

fn face_sheet(s: &AppState, face: &FaceMeta, p: &Palette) -> El {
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
                        .on_press(|st: &mut AppState| st.tab = Tab::Code)
                        .child(text("Show in code").font(META_STRONG).color(p.text_muted)),
                ),
        );
    floating(sheet, p)
}

fn params_rail(s: &AppState, p: &Palette, frame: Frame) -> El {
    const CELL_MIN: f32 = 128.0;
    const CELL_H: f32 = 38.0;
    const GAP: f32 = 26.0;
    const ACTIONS_W: f32 = 132.0;
    const MAX_ROWS: usize = 3;

    let params = &s.doc.params;
    // Every parameter keeps its label and value readable: when they stop fitting side by side
    // the rail grows a second row instead of clipping the last one.
    let room = frame.content_w() - 40.0 - GAP - ACTIONS_W;
    let per_row =
        (((room + GAP) / (CELL_MIN + GAP)).floor() as usize).clamp(1, params.len().max(1));
    let rows = params.len().div_ceil(per_row).max(1);
    let shown = rows.min(MAX_ROWS);

    let mut cells = col()
        .key("param_cells")
        .grow(1.0)
        .w(0.0)
        .min_w(0.0)
        .gap(10.0);
    if params.is_empty() {
        cells = cells.child(
            text("This file declares no bounded parameters.")
                .font(BODY)
                .color(p.text_dim),
        );
    }
    for start in (0..params.len()).step_by(per_row) {
        let mut line = row().w_full().h(CELL_H).gap(GAP);
        for idx in start..start + per_row {
            line = line.child(if idx < params.len() {
                param_cell(s, idx, p)
            } else {
                el().w(0.0).grow(1.0)
            });
        }
        cells = cells.child(line);
    }
    let cells_h = shown as f32 * CELL_H + (shown - 1) as f32 * 10.0;
    if rows > MAX_ROWS {
        cells = cells
            .h(cells_h)
            .scroll(ScrollSpec::default())
            .scroll_edge_fade(12.0);
    }

    row()
        .key("params_dock")
        .w_full()
        .h(cells_h + 24.0)
        .px(20.0)
        .gap(GAP)
        .items_center()
        .fill(p.sidebar)
        .child(cells)
        .child(param_actions(s, p))
}

fn param_cell(s: &AppState, idx: usize, p: &Palette) -> El {
    let spec = &s.doc.params[idx];
    let val = s.param_value(&spec.name);
    let modified = s.is_param_modified(&spec.name);
    let (min_v, max_v) = (spec.min, spec.max);
    let span = (max_v - min_v).max(1e-4);
    let decimals = if spec.step < 0.1 {
        2
    } else if spec.step < 1.0 {
        1
    } else {
        0
    };
    let (dec, inc, drag) = (spec.name.clone(), spec.name.clone(), spec.name.clone());

    col()
        .key(format!("param_card_{idx}"))
        .grow(1.0)
        .w(0.0)
        .min_w(0.0)
        .gap(4.0)
        .help(format!(
            "{}: {min_v:.decimals$} to {max_v:.decimals$} {}",
            spec.name, spec.unit
        ))
        .child(
            row()
                .w_full()
                .px(3.0)
                .items_baseline()
                .justify_between()
                .gap(6.0)
                .child(text(&spec.label).font(META).color(if modified {
                    p.text
                } else {
                    p.text_muted
                }))
                .child(
                    text(format!("{val:.decimals$} {}", spec.unit))
                        .font(MONO)
                        .color(p.text),
                ),
        )
        .child(
            row()
                .w_full()
                .gap(2.0)
                .items_center()
                .child(nudge(
                    format!("param_dec_{idx}"),
                    Glyph::Minus,
                    p,
                    move |st| st.step_param(&dec, -1.0),
                ))
                .child(slider(
                    format!("param_slider_{idx}"),
                    SliderLook {
                        frac: (val - min_v) / span,
                        origin: modified.then_some((spec.value - min_v) / span),
                        fill: if modified { p.accent } else { p.text_dim },
                    },
                    p,
                    move |st, t| st.set_param(&drag, min_v + t * (max_v - min_v)),
                ))
                .child(nudge(
                    format!("param_inc_{idx}"),
                    Glyph::Plus,
                    p,
                    move |st| st.step_param(&inc, 1.0),
                )),
        )
}

/// `Keep` is the one accent-filled control in the app, and it exists only while there is
/// something to keep.
fn param_actions(s: &AppState, p: &Palette) -> El {
    if !s.has_unsaved_edits() {
        let note = if s.source_error.is_some() {
            "Last good values"
        } else {
            "Matches file"
        };
        return row()
            .key("param_synced")
            .child(text(note).font(META).color(p.text_dim));
    }
    row()
        .key("param_actions")
        .gap(4.0)
        .items_center()
        .child(
            quiet_button("btn_reset_edits", p)
                .h(28.0)
                .px(11.0)
                .on_press(|st: &mut AppState| st.reset_edits())
                .child(text("Reset").font(LABEL).color(p.text_muted)),
        )
        .child(
            el().key("btn_keep_edits")
                .h(28.0)
                .px(16.0)
                .center()
                .radius(p.rounded(1.1))
                .continuous_corners()
                .fill(p.accent)
                .shadow(2.0, 8.0, p.shadow)
                .hover_brightness(1.06)
                .press_scale(0.97)
                .help("Write these values into the file")
                .on_press(|st: &mut AppState| st.keep_edits())
                .child(
                    text("Keep")
                        .font(TextStyle::new(12.0, 600.0))
                        .color(p.on_accent),
                ),
        )
}

// ------------------------------------------------------------------------------------------------
// Code: the source with proof results beside each `must`, and the named faces it can refer to
// ------------------------------------------------------------------------------------------------

fn code_tab(s: &AppState, p: &Palette, frame: Frame) -> El {
    row()
        .key("tab_body_code")
        .grow(1.0)
        .min_h(0.0)
        .min_w(0.0)
        .child(source_pane(s, p, frame))
        .child(face_directory(s, p, frame))
}

/// Rows brought into view stop this far from the pane's faded edges.
const REVEAL_MARGIN: f32 = 28.0;

fn source_pane(s: &AppState, p: &Palette, frame: Frame) -> El {
    let lines = if s.code_show_diff {
        diff_lines(s, p)
    } else {
        source_lines(s, p)
    };

    let note = if s.code_show_diff {
        let count = |kind| s.code_diff_lines.iter().filter(|l| l.kind == kind).count();
        row()
            .gap(6.0)
            .items_baseline()
            .child(
                text(format!("+{}", count(DiffLineKind::Added)))
                    .font(META_NUM)
                    .color(p.pass),
            )
            .child(
                text(format!("−{}", count(DiffLineKind::Removed)))
                    .font(META_NUM)
                    .color(p.fail),
            )
    } else {
        text(format!("{} lines", s.doc.source.lines().count()))
            .font(META)
            .color(p.text_dim)
    };

    let segment = |key: &'static str, label: &'static str, diff: bool| {
        let active = s.code_show_diff == diff;
        pill_button(key, active, p)
            .h(23.0)
            .px(10.0)
            .gap(6.0)
            .on_press(move |st: &mut AppState| st.show_code_diff(diff))
            .child(
                text(label)
                    .font(META_STRONG)
                    .color(if active { p.text } else { p.text_muted }),
            )
    };
    let mut changes = segment("code_diff_toggle", "Changes", true)
        .help("Unsaved edits, or changes since the last commit (C)");
    if s.has_unsaved_edits() {
        changes = changes.child(el().size(5.0, 5.0).radius(2.5).fill(p.accent));
    }
    let actions = row()
        .gap(8.0)
        .items_center()
        .child(
            segmented("code_view_switch", p)
                .child(segment("code_source_toggle", "Source", false))
                .child(changes),
        )
        .child(open_editor_button("code_open_editor", !frame.compact, p));

    col()
        .key("code_source_pane")
        .w(0.0)
        .grow(1.0 - frame.directory_share())
        .min_w(0.0)
        .min_h(0.0)
        .h_full()
        .child(pane_header(
            row()
                .gap(8.0)
                .min_w(0.0)
                .shrink()
                .items_baseline()
                .child(
                    text(s.display_filename())
                        .font(TITLE)
                        .color(p.text)
                        .truncate()
                        .shrink(),
                )
                .child(note),
            actions,
        ))
        .child(lines)
}

fn code_scroller(key: &'static str) -> El {
    col()
        .key(key)
        .grow(1.0)
        .min_h(0.0)
        .w_full()
        .scroll(ScrollSpec::default())
        .scroll_edge_fade(18.0)
        .scroll_margin(REVEAL_MARGIN)
        .pt(4.0)
        .pb(20.0)
}

/// Marks the line that defines the selected face: a thin accent edge on a barely lifted row.
fn code_highlight(line: El, on: bool, p: &Palette) -> El {
    if on {
        line.border_sides([0.0, 0.0, 0.0, 2.0], p.accent)
    } else {
        line
    }
}

fn source_lines(s: &AppState, p: &Palette) -> El {
    let mut lines = code_scroller("code_scroll")
        .on_mount(|st: &mut AppState, tx: &mut Tx| reveal_code_line(st, tx, false));
    for (idx, line) in s.doc.source.lines().enumerate() {
        let line_no = idx + 1;
        let trimmed = line.trim_start();
        let rule = trimmed
            .starts_with("must ")
            .then(|| must_result(trimmed, s));
        let failed = rule
            .as_ref()
            .is_some_and(|r| r.severity == Some(Severity::Fail));
        let highlighted = s.highlighted_code_line == Some(line_no);

        // The note after a statement stays on its line when both fit whole, and otherwise drops
        // to a line of its own under the statement, still at the code margin.
        let mut content = row()
            .grow(1.0)
            .w(0.0)
            .min_w(0.0)
            .flex_wrap()
            .gaps(0.0, 12.0)
            .child(
                text(if line.is_empty() { " " } else { line })
                    .font(CODE)
                    .color(p.text)
                    .spans(tokenize_parts_line(line, p))
                    .wrap_anywhere()
                    .shrink(),
            );
        if let Some(rule) = rule {
            content = content.child(
                row()
                    .h(CODE_LINE_H)
                    .gap(10.0)
                    .items_center()
                    .child(result_pill(rule.severity, p))
                    .child(text(rule.evidence).font(MONO_SMALL).color(p.text_muted)),
            );
        } else if let Some(spec) = s
            .doc
            .params
            .iter()
            .find(|spec| is_param_line(trimmed, &spec.name) && s.is_param_modified(&spec.name))
        {
            content = content.child(
                row().h(CODE_LINE_H).items_center().child(
                    text(format!(
                        "now {:.2} {}",
                        s.param_value(&spec.name),
                        spec.unit
                    ))
                    .font(MONO_SMALL)
                    .color(p.accent_ink),
                ),
            );
        }

        let ground = if failed {
            p.fail_soft.alpha(0.6)
        } else if highlighted {
            p.surface
        } else {
            Color::TRANSPARENT
        };
        let number = if failed {
            p.fail
        } else if highlighted {
            p.text
        } else {
            p.text_dim.alpha(0.7)
        };
        let line = row()
            .key(format!("code_ln_{line_no}"))
            .w_full()
            .pr(8.0)
            .gap(16.0)
            .items_start()
            .fill(ground)
            .hover(p.text.alpha(0.025))
            .on_press(move |st: &mut AppState, tx: &mut Tx| {
                st.select_code_line(line_no);
                reveal_face_row(st, tx, true);
            })
            .child(
                text(line_no.to_string())
                    .w(36.0)
                    .align(Align::End)
                    .font(CODE)
                    .color(number),
            )
            .child(content);
        lines = lines.child(code_highlight(line, highlighted, p));
    }
    lines
}

/// Unified diff with both line numbers. Tints mark whole lines; a stronger one marks the few
/// characters that really changed, which for a kept slider is a single number.
fn diff_lines(s: &AppState, p: &Palette) -> El {
    let mut lines = code_scroller("code_diff_scroll");
    if s.code_diff_lines.is_empty() {
        let note = match s.code_diff_base {
            CodeDiffBase::KeptFile => {
                "No unsaved edits, and no commit of this file to compare with."
            }
            CodeDiffBase::GitHead => "No unsaved or uncommitted changes.",
        };
        return lines.child(empty_note(note, p).px(20.0));
    }
    lines = lines.child(
        text(match s.code_diff_base {
            CodeDiffBase::KeptFile => "Unsaved edits against the kept file",
            CodeDiffBase::GitHead => "Kept file against the last commit",
        })
        .font(META)
        .color(p.text_dim)
        .px(20.0)
        .pb(8.0),
    );

    // Dim syntax ink is tuned for the plain canvas; tinted rows need one step more.
    let on_tint = Palette {
        text_dim: p.text_muted,
        ..p.clone()
    };
    let edits = edited_ranges(&s.code_diff_lines);
    for (idx, line) in s.code_diff_lines.iter().enumerate() {
        if line.kind == DiffLineKind::HunkHeader {
            lines = lines.child(
                row()
                    .key(format!("code_diff_ln_{idx}"))
                    .w_full()
                    .h(24.0)
                    .mt(if idx == 0 { 0.0 } else { 10.0 })
                    .pl(DIFF_TEXT_X)
                    .items_center()
                    .fill(p.surface)
                    .child(text(&line.text).font(MONO_SMALL).color(p.text_dim)),
            );
            continue;
        }
        let (sign, ground, ink, syntax) = match line.kind {
            DiffLineKind::Added => ("+", p.pass_soft, p.pass, &on_tint),
            DiffLineKind::Removed => ("−", p.fail_soft, p.fail, &on_tint),
            _ => ("", Color::TRANSPARENT, p.text_dim, p),
        };
        let number = |n: Option<usize>, width: f32| {
            text(n.map(|n| n.to_string()).unwrap_or_default())
                .w(width)
                .align(Align::End)
                .font(CODE)
                .color(syntax.text_dim)
        };
        let mut code = text(if line.text.is_empty() {
            " "
        } else {
            &line.text
        })
        .font(CODE)
        .color(p.text)
        .spans(tokenize_parts_line(&line.text, syntax))
        .wrap_anywhere()
        .grow(1.0)
        .w(0.0);
        if let Some(range) = &edits[idx] {
            code = code.span_box(range.clone(), SpanBox::new().bg(ink.alpha(0.24)));
        }
        let mut item = row()
            .key(format!("code_diff_ln_{idx}"))
            .w_full()
            .pr(16.0)
            .items_start()
            .fill(ground)
            .child(number(line.old_line, 36.0))
            .child(number(line.new_line, 32.0))
            .child(
                text(sign)
                    .w(DIFF_TEXT_X - 68.0)
                    .align(Align::Center)
                    .font(CODE)
                    .color(ink),
            )
            .child(code);
        if let Some(new_line) = line.new_line {
            item =
                item.hover(p.text.alpha(0.025))
                    .on_press(move |st: &mut AppState, tx: &mut Tx| {
                        st.select_code_line(new_line);
                        reveal_face_row(st, tx, true);
                    });
        }
        let highlighted = line.new_line.is_some() && line.new_line == s.highlighted_code_line;
        lines = lines.child(code_highlight(item, highlighted, p));
    }
    lines
}

/// For each diff line, the bytes that differ from the line it replaced or was replaced by. `None`
/// for context, for lines without a counterpart, and for pairs too different to compare.
fn edited_ranges(lines: &[CodeDiffLine]) -> Vec<Option<Range<usize>>> {
    let mut out = vec![None; lines.len()];
    let run = |from: usize, kind: DiffLineKind| {
        lines[from..].iter().take_while(|l| l.kind == kind).count()
    };
    let mut at = 0;
    while at < lines.len() {
        let removed = run(at, DiffLineKind::Removed);
        if removed == 0 {
            at += 1;
            continue;
        }
        let added = run(at + removed, DiffLineKind::Added);
        if added == removed {
            for (old, new) in (at..at + removed).zip(at + removed..at + removed + added) {
                if let Some((was, is)) = edited_range(&lines[old].text, &lines[new].text) {
                    out[old] = Some(was);
                    out[new] = Some(is);
                }
            }
        }
        at += removed + added;
    }
    out
}

/// The differing middle of two lines, widened to whole words and numbers.
fn edited_range(old: &str, new: &str) -> Option<(Range<usize>, Range<usize>)> {
    let in_word = |c: char| c.is_alphanumeric() || matches!(c, '_' | '.');
    let head: usize = old
        .chars()
        .zip(new.chars())
        .take_while(|(a, b)| a == b)
        .map(|(a, _)| a.len_utf8())
        .sum();
    let tail: usize = old[head..]
        .chars()
        .rev()
        .zip(new[head..].chars().rev())
        .take_while(|(a, b)| a == b)
        .map(|(a, _)| a.len_utf8())
        .sum();
    let widen = |line: &str| {
        let word_before: usize = line[..head]
            .chars()
            .rev()
            .take_while(|c| in_word(*c))
            .map(char::len_utf8)
            .sum();
        let end = line.len() - tail;
        let word_after: usize = line[end..]
            .chars()
            .take_while(|c| in_word(*c))
            .map(char::len_utf8)
            .sum();
        head - word_before..end + word_after
    };
    let (was, is) = (widen(old), widen(new));
    let small = |range: &Range<usize>, line: &str| {
        !range.is_empty() && range.len() * 2 <= line.trim().len()
    };
    (small(&was, old) && small(&is, new)).then_some((was, is))
}

/// Brings the line behind the selection into view, leaving the changes list if it is not there.
fn reveal_code_line(s: &mut AppState, tx: &mut Tx, glide: bool) {
    let Some(line) = s.highlighted_code_line else {
        return;
    };
    let mut target = ("code_scroll", format!("code_ln_{line}"));
    if s.code_show_diff {
        match s
            .code_diff_lines
            .iter()
            .position(|l| l.new_line == Some(line))
        {
            Some(idx) => target = ("code_diff_scroll", format!("code_diff_ln_{idx}")),
            None => s.show_code_diff(false),
        }
    }
    reveal(tx, target, glide);
}

fn reveal_face_row(s: &mut AppState, tx: &mut Tx, glide: bool) {
    let row = s
        .selected_face
        .and_then(|id| s.mesh.faces.iter().position(|f| f.face_id == id));
    if let Some(idx) = row {
        reveal(tx, ("face_dir_scroll", format!("face_dir_{idx}")), glide);
    }
}

fn reveal(tx: &mut Tx, (pane, row): (&'static str, String), glide: bool) {
    if glide {
        tx.scroll_center_unless_visible_in(pane, row);
    } else {
        tx.scroll_center_unless_visible_in_instant(pane, row);
    }
}

fn face_directory(s: &AppState, p: &Palette, frame: Frame) -> El {
    let head = |label: &str| text(label).font(META).color(p.text_dim);
    // Paths come first: a measurement column shows only when the longest path still fits whole.
    let longest = s.mesh.faces.iter().map(|f| f.path.chars().count()).max();
    let path_w = longest.unwrap_or(0).min(26) as f32 * MONO_SMALL.size * MONO_ADVANCE;
    let spare = frame.content_w() * frame.directory_share() - 40.0 - path_w - 70.0;
    let show_area = spare >= 90.0;
    let show_surface = spare >= 90.0 + 76.0;

    let mut header = row()
        .w_full()
        .px(20.0)
        .pb(6.0)
        .gap(12.0)
        .child(head("Face").grow(1.0));
    if show_surface {
        header = header.child(head("Surface").w(64.0).align(Align::End));
    }
    if show_area {
        header = header.child(head("Area").w(78.0).align(Align::End));
    }
    header = header.child(head("Overhang").w(58.0).align(Align::End));

    let mut list = col()
        .key("face_dir_scroll")
        .grow(1.0)
        .min_h(0.0)
        .w_full()
        .scroll(ScrollSpec::default())
        .scroll_edge_fade(18.0)
        .scroll_margin(REVEAL_MARGIN)
        .on_mount(|st: &mut AppState, tx: &mut Tx| reveal_face_row(st, tx, false))
        .px(12.0)
        .pb(16.0)
        .gap(1.0);
    if s.mesh.faces.is_empty() {
        list = list.child(empty_note(
            "Named faces appear here once the solid builds.",
            p,
        ));
    }
    for (idx, face) in s.mesh.faces.iter().enumerate() {
        let selected = s.selected_face == Some(face.face_id);
        let over = face.overhang_deg > s.cal.max_overhang_deg;
        let face_id = face.face_id;
        let mut item = list_row(format!("face_dir_{idx}"), selected, p)
            .h(26.0)
            .gap(12.0)
            .on_press(move |st: &mut AppState, tx: &mut Tx| {
                st.select_face(Some(face_id));
                reveal_code_line(st, tx, true);
            })
            .child(face_path(&face.path, p).grow(1.0).shrink());
        if show_surface {
            let (kind, diameter) = surface_name(face.kind);
            let label = match diameter {
                Some(d) => text(format!("Ø{d:.2}")).font(MONO_SMALL),
                None => text(kind).font(META),
            };
            item = item.child(label.w(64.0).align(Align::End).color(p.text_muted));
        }
        if show_area {
            item = item.child(
                text(format!("{} mm²", thousands(face.area_mm2, 0)))
                    .w(78.0)
                    .align(Align::End)
                    .font(MONO_SMALL)
                    .color(p.text_muted),
            );
        }
        item = item.child(
            text(format!("{:.0}°", face.overhang_deg))
                .w(58.0)
                .align(Align::End)
                .font(MONO_SMALL)
                .color(if over { p.warn } else { p.text_dim }),
        );
        list = list.child(item);
    }

    col()
        .key("face_dir_pane")
        .w(0.0)
        .grow(frame.directory_share())
        .min_w(0.0)
        .min_h(0.0)
        .h_full()
        .fill(p.sidebar)
        .child(pane_header(
            row()
                .gap(8.0)
                .items_baseline()
                .child(text("Named faces").font(TITLE).color(p.text))
                .child(
                    text(s.mesh.faces.len().to_string())
                        .font(META_NUM)
                        .color(p.text_dim),
                ),
            if s.selected_face.is_some() {
                ghost_button("face_dir_show_3d", p)
                    .on_press(|st: &mut AppState| st.tab = Tab::View)
                    .child(text("Show in 3D").font(META_STRONG).color(p.text_muted))
            } else {
                el()
            },
        ))
        .child(header)
        .child(list)
}

/// A face path with its part name receding, so the eye lands on the face itself.
fn face_path(path: &str, p: &Palette) -> El {
    let split = path.find('.').map_or(0, |dot| dot + 1);
    text(path)
        .font(MONO_SMALL)
        .color(p.text)
        .spans(vec![Span::new(0, split).color(p.text_dim)])
        .truncate_middle()
}

struct MustResult {
    /// `None` when no check covers the rule: unknown never reads as a pass.
    severity: Option<Severity>,
    evidence: String,
}

/// Finds the proof result that answers one `must` line, with the number behind it.
fn must_result(line: &str, s: &AppState) -> MustResult {
    let lower = line.to_ascii_lowercase();
    let checks = &s.proof.checks;

    if ["hold", "safety_factor", "stress"]
        .iter()
        .any(|w| lower.contains(w))
    {
        let target = parse_safety_factor(line).unwrap_or(s.sim_target());
        return MustResult {
            severity: Some(sim_severity(s, target)),
            evidence: format!(
                "{:.1}× in Z",
                s.sim.safety_factor_z.min(s.sim.safety_factor_xy)
            ),
        };
    }

    let from_check = |found: Option<&CheckItem>| MustResult {
        severity: found.map(|c| c.severity),
        evidence: found.map_or_else(
            || "no check covers this rule".to_string(),
            |c| leading_quantity(&typographic(&c.measured)),
        ),
    };
    let by_code = |code: DiagnosticCode| {
        checks
            .iter()
            .filter(|c| c.code == code)
            .find(|c| c.face.as_deref().is_some_and(|f| lower.contains(f)))
            .or_else(|| checks.iter().find(|c| c.code == code))
    };

    if ["clash", "clear", "intersect"]
        .iter()
        .any(|w| lower.contains(w))
    {
        let mut result = from_check(by_code(DiagnosticCode::Clash));
        if lower.contains("swing") && s.sim.swept_collision {
            result.severity = Some(Severity::Fail);
        }
        return result;
    }
    let code = if lower.contains("wall") {
        Some(DiagnosticCode::Wall)
    } else if lower.contains("overhang") {
        Some(DiagnosticCode::Overhang)
    } else if ["solid", "watertight"].iter().any(|w| lower.contains(w)) {
        Some(DiagnosticCode::Solid)
    } else if ["fit", "bore", "seat"].iter().any(|w| lower.contains(w)) {
        Some(DiagnosticCode::Fit)
    } else {
        None
    };
    from_check(code.and_then(by_code))
}

fn result_pill(severity: Option<Severity>, p: &Palette) -> El {
    let (label, ink, fill) = match severity {
        Some(Severity::Pass) => ("PASS", p.pass, p.pass_soft),
        Some(Severity::Warn) => ("WARN", p.warn, p.warn_soft),
        Some(Severity::Fail) => ("FAIL", p.fail, p.fail_soft),
        None => ("NOT CHECKED", p.text_muted, p.surface),
    };
    row()
        .h(16.0)
        .px(6.0)
        .center()
        .radius(p.rounded(0.7))
        .fill(fill)
        .child(
            text(label)
                .font(TextStyle::new(9.5, 600.0).tracking(0.5))
                .color(ink),
        )
}

fn is_param_line(trimmed: &str, name: &str) -> bool {
    trimmed
        .strip_prefix("param ")
        .and_then(|rest| rest.trim_start().strip_prefix(name))
        .is_some_and(|rest| rest.starts_with([' ', '=']))
}

/// Quiet syntax ink: structure recedes, names and numbers stay at full strength.
fn tokenize_parts_line(line: &str, p: &Palette) -> Vec<Span> {
    let keyword = blend(p.text_muted, p.info, 0.45);
    let string = blend(p.text_muted, p.pass, 0.5);
    let number = blend(p.text, p.warn, 0.4);
    let mut spans = Vec::new();
    let bytes = line.as_bytes();
    let mut i = 0;

    while i < bytes.len() {
        let b = bytes[i];
        if b == b'#' || (b == b'/' && bytes.get(i + 1) == Some(&b'/')) {
            spans.push(Span::new(i, bytes.len()).color(p.text_dim));
            break;
        }
        if b == b'"' {
            let start = i;
            i += 1;
            while i < bytes.len() {
                match bytes[i] {
                    b'\\' => i += 2,
                    b'"' => {
                        i += 1;
                        break;
                    }
                    _ => i += 1,
                }
            }
            i = i.min(bytes.len());
            spans.push(Span::new(start, i).color(string));
            continue;
        }
        if b.is_ascii_digit() {
            let start = i;
            while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
                i += 1;
            }
            let unit = i;
            spans.push(Span::new(start, unit).color(number));
            while i < bytes.len() && bytes[i].is_ascii_alphabetic() {
                i += 1;
            }
            if i > unit {
                spans.push(Span::new(unit, i).color(p.text_dim));
            }
            continue;
        }
        if b.is_ascii_alphabetic() || b == b'_' {
            let start = i;
            while i < bytes.len() && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                i += 1;
            }
            let word = &line[start..i];
            if matches!(
                word,
                "parts" | "param" | "buy" | "must" | "part" | "profile"
            ) {
                spans.push(Span::new(start, i).color(keyword));
            } else if matches!(
                word,
                "in" | "step" | "x" | "mm" | "deg" | "N" | "MPa" | "g" | "eur" | "EUR"
            ) {
                spans.push(Span::new(start, i).color(p.text_dim));
            }
            continue;
        }
        if b.is_ascii_punctuation() && b != b'_' {
            spans.push(Span::new(i, i + 1).color(p.text_dim));
        }
        i += 1;
    }
    spans
}

// ------------------------------------------------------------------------------------------------
// Try It: load the part, watch the margins, read the audit
// ------------------------------------------------------------------------------------------------

/// Safety factor the model itself asks for (`must hold … safety_factor: X`).
fn parse_safety_factor(line: &str) -> Option<f32> {
    let rest = line.split("safety_factor").nth(1)?;
    let number: String = rest
        .trim_start_matches([':', '=', '>', ' '])
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    number.parse().ok().filter(|v: &f32| *v > 0.0)
}

/// Judges the simulated margins against `target`. The engine only fails below its own floor, so
/// a part that holds but misses the declared margin is a warning rather than a pass.
fn sim_severity(s: &AppState, target: f32) -> Severity {
    if !s.sim.passed {
        Severity::Fail
    } else if s.sim.safety_factor_z.min(s.sim.safety_factor_xy) < target {
        Severity::Warn
    } else {
        Severity::Pass
    }
}

trait SimTarget {
    fn sim_target(&self) -> f32;
}

impl SimTarget for AppState {
    fn sim_target(&self) -> f32 {
        self.doc
            .must_rules
            .iter()
            .find_map(|rule| parse_safety_factor(&rule.raw))
            .unwrap_or(2.0)
    }
}

fn try_it_tab(s: &AppState, p: &Palette, frame: Frame) -> El {
    let bench_w = if frame.compact { 320.0 } else { 384.0 };
    col()
        .key("tab_body_try")
        .grow(1.0)
        .min_h(0.0)
        .min_w(0.0)
        .child(
            row()
                .grow(1.0)
                .min_h(0.0)
                .min_w(0.0)
                .child(
                    el().key("try_vp_pane")
                        .grow(1.0)
                        .min_w(0.0)
                        .h_full()
                        .child(viewport_stage(s, p, frame, false)),
                )
                .child(test_bench(s, p).w(bench_w)),
        )
        .child(proof_audit(s, p, frame))
}

fn test_bench(s: &AppState, p: &Palette) -> El {
    let target = s.sim_target();
    let (status, severity) = if s.sim.swept_collision {
        ("Collision", Severity::Fail)
    } else {
        match sim_severity(s, target) {
            Severity::Fail => ("Overloaded", Severity::Fail),
            Severity::Warn => ("Below target", Severity::Warn),
            Severity::Pass => ("Within limits", Severity::Pass),
        }
    };

    let mut inputs = row().w_full().gap(24.0).child(bench_input(
        "load",
        BenchInput {
            label: "Load",
            value: s.sim_inputs.load_n,
            unit: "N",
            range: [10.0, 120.0],
            step: 5.0,
        },
        p,
        AppState::set_load_n,
    ));
    let articulated = s.doc.model_kind == ModelKind::CableClip;
    if articulated {
        inputs = inputs.child(bench_input(
            "swing",
            BenchInput {
                label: "Latch swing",
                value: s.sim_inputs.latch_angle_deg,
                unit: "°",
                range: [0.0, 65.0],
                step: 5.0,
            },
            p,
            AppState::set_latch_angle,
        ));
    }

    let mut load = col().w_full().gap(12.0).child(inputs);
    if articulated || s.sim.swept_collision {
        // The headline fits one line; the swept range behind it stays in the tooltip.
        let note = s.sim.swept_note.replace("..", " to ");
        let headline = note.split(" (").next().unwrap_or(&note).to_string();
        load = load.child(
            text(if s.sim.swept_collision {
                note.clone()
            } else {
                headline
            })
            .help(note)
            .font(NOTE)
            .color(if s.sim.swept_collision {
                p.fail
            } else {
                p.text_dim
            })
            .wrap(),
        );
    }

    let critical = s.sim.critical_face.clone();
    let critical_label = if critical.is_empty() {
        "None".to_string()
    } else {
        critical.clone()
    };
    let stats = row()
        .w_full()
        .gap(20.0)
        .items_start()
        .child(stat(
            "Peak stress",
            measure(&format!("{:.1}", s.sim.peak_stress_mpa), "MPa", STAT, p),
            p,
        ))
        .child(stat(
            "Deflection",
            measure(&format!("{:.3}", s.sim.deflection_mm), "mm", STAT, p),
            p,
        ))
        .child(
            quiet(col().key("crit_face_tile"), p)
                .grow(1.0)
                .min_w(0.0)
                .gap(3.0)
                .help("Show this face in the viewport")
                .on_press(move |st: &mut AppState| {
                    if !critical.is_empty() {
                        st.select_face_by_path(&critical);
                    }
                })
                .child(text("Critical face").font(META).color(p.text_dim))
                .child(
                    row()
                        .h(22.5)
                        .items_center()
                        .child(text(critical_label).font(MONO).color(p.text)),
                ),
        );

    let highest = s
        .sim
        .safety_factor_xy
        .max(s.sim.safety_factor_z)
        .max(target);
    let scale = [5.0, 10.0, 20.0, 50.0]
        .into_iter()
        .find(|top| highest <= *top * 0.98)
        .unwrap_or(100.0);

    col()
        .key("try_bench_pane")
        .h_full()
        .min_h(0.0)
        .fill(p.sidebar)
        .scroll(ScrollSpec::default())
        .scroll_edge_fade(18.0)
        .px(24.0)
        .pt(14.0)
        .pb(16.0)
        .gap(15.0)
        .child(
            row()
                .w_full()
                .items_center()
                .justify_between()
                .child(text("Test bench").font(TITLE).color(p.text))
                .child(
                    row()
                        .gap(6.0)
                        .items_center()
                        .child(severity_glyph(severity, 13.0, p))
                        .child(text(status).font(LABEL).color(p.text)),
                ),
        )
        .child(load)
        .child(hairline(p))
        .child(
            row()
                .w_full()
                .items_baseline()
                .justify_between()
                .child(text("Anisotropic stress").font(TITLE).color(p.text))
                .child(text("Estimated").font(META).color(p.text_dim)),
        )
        .child(stats)
        .child(
            col()
                .w_full()
                .gap(13.0)
                .child(safety_gauge(
                    "Along layers",
                    "XY",
                    s.sim.safety_factor_xy,
                    s.sim.yield_xy_mpa,
                    target,
                    scale,
                    p,
                ))
                .child(safety_gauge(
                    "Across layers",
                    "Z",
                    s.sim.safety_factor_z,
                    s.sim.yield_z_mpa,
                    target,
                    scale,
                    p,
                )),
        )
}

struct BenchInput {
    label: &'static str,
    value: f32,
    unit: &'static str,
    range: [f32; 2],
    step: f32,
}

fn bench_input(
    key: &'static str,
    input: BenchInput,
    p: &Palette,
    set: fn(&mut AppState, f32),
) -> El {
    let BenchInput {
        label,
        value,
        unit,
        range: [min, max],
        step,
    } = input;
    col()
        .key(format!("bench_{key}"))
        .w(0.0)
        .grow(1.0)
        .gap(4.0)
        .child(
            row()
                .w_full()
                .items_center()
                .justify_between()
                .child(text(label).font(META).color(p.text_dim))
                .child(
                    row()
                        .gap(2.0)
                        .child(nudge(
                            format!("bench_{key}_dec"),
                            Glyph::Minus,
                            p,
                            move |st| {
                                set(st, (value - step).max(min));
                            },
                        ))
                        .child(nudge(
                            format!("bench_{key}_inc"),
                            Glyph::Plus,
                            p,
                            move |st| {
                                set(st, (value + step).min(max));
                            },
                        )),
                ),
        )
        .child(measure(&format!("{value:.0}"), unit, READOUT, p))
        .child(slider(
            format!("bench_{key}_slider"),
            SliderLook {
                frac: (value - min) / (max - min),
                origin: None,
                fill: p.text_muted,
            },
            p,
            move |st, t| set(st, (min + t * (max - min)).round()),
        ))
}

fn stat(label: &'static str, value: El, p: &Palette) -> El {
    col()
        .gap(3.0)
        .child(text(label).font(META).color(p.text_dim))
        .child(value)
}

/// A number with its unit set smaller and quieter on the same baseline.
fn measure(value: &str, unit: &str, font: TextStyle, p: &Palette) -> El {
    let tight = matches!(unit, "°" | "×");
    row()
        .gap(if tight { 0.0 } else { font.size * 0.17 })
        .items_baseline()
        .child(text(value).font(font).color(p.text))
        .child(
            text(unit)
                .font(if tight {
                    font
                } else {
                    TextStyle::new((font.size * 0.55).max(11.0), 400.0)
                })
                .color(p.text_dim),
        )
}

fn safety_gauge(
    title: &'static str,
    axis: &'static str,
    factor: f32,
    yield_mpa: f32,
    target: f32,
    scale: f32,
    p: &Palette,
) -> El {
    let fill = if factor < 1.0 {
        p.fail
    } else if factor < target {
        p.warn
    } else {
        p.pass
    };
    let (frac, mark) = (
        (factor / scale).clamp(0.0, 1.0),
        (target / scale).clamp(0.0, 1.0),
    );
    let (track, tick, gap) = (p.surface_hover, p.text, p.sidebar);
    let rounding = p.rounded(0.5).min(3.0);

    col()
        .key(format!("gauge_{axis}"))
        .w_full()
        .gap(5.0)
        .child(
            row()
                .w_full()
                .items_baseline()
                .justify_between()
                .child(
                    row()
                        .gap(8.0)
                        .items_baseline()
                        .child(text(title).font(LABEL).color(p.text))
                        .child(
                            text(format!("{axis} yield {yield_mpa:.0} MPa"))
                                .font(META)
                                .color(p.text_dim),
                        ),
                )
                .child(measure(&format!("{factor:.1}"), "×", STAT, p)),
        )
        .child(
            canvas_with(move |[w, _h], _scale| {
                let x = w * mark;
                Shape::new()
                    .rounded_rect([0.0, 5.0, w, 6.0], rounding, track)
                    .rounded_rect([0.0, 5.0, (w * frac).max(6.0), 6.0], rounding, fill)
                    // The target reads as a notch cut through the bar, then a tall mark.
                    .rect([x - 2.5, 5.0, 5.0, 6.0], gap)
                    .rounded_rect([x - 0.75, 1.0, 1.5, 14.0], 0.75, tick)
            })
            .w_full()
            .h(16.0)
            .label(format!(
                "{title}: safety factor {factor:.1}, target {target:.1}"
            )),
        )
        .child(
            row()
                .w_full()
                .child(el().w_frac(mark))
                .child(
                    text(format!("{target:.1}× min"))
                        .font(META_STRONG)
                        .color(p.text_muted)
                        .ml(-1.0),
                )
                .child(el().grow(1.0))
                .child(
                    text(format!("{scale:.0}×"))
                        .font(META_NUM)
                        .color(p.text_dim),
                ),
        )
}

fn proof_audit(s: &AppState, p: &Palette, frame: Frame) -> El {
    const FACE_W: f32 = 140.0;
    const MEASURED_W: f32 = 196.0;
    const LIMIT_W: f32 = 158.0;
    const EVIDENCE_W: f32 = 70.0;
    const CODE_W: f32 = 74.0;
    let wide = !frame.compact;
    let row_h = if wide { 30.0 } else { 27.0 };
    // Full titles where the longest one fits; otherwise every row uses its short name, so the
    // column never mixes the two or cuts one off.
    let wide_only = if wide {
        FACE_W + EVIDENCE_W + 32.0
    } else {
        0.0
    };
    let gaps = 13.0 + 12.0 + 48.0 + 40.0;
    let fixed = wide_only + CODE_W + MEASURED_W + LIMIT_W + gaps;
    let longest = s.proof.checks.iter().map(|c| c.title.chars().count()).max();
    let full_titles =
        frame.content_w() - fixed >= longest.unwrap_or(0) as f32 * BODY.size * SANS_ADVANCE;

    let head = |label: &str| text(label).font(META).color(p.text_dim);
    let mut header = row()
        .w_full()
        .px(20.0)
        .pb(6.0)
        .gap(16.0)
        .child(el().w(13.0))
        .child(head("Check").grow(1.0));
    if wide {
        header = header.child(head("Face").w(FACE_W));
    }
    header = header
        .child(head("Measured").w(MEASURED_W))
        .child(head("Limit").w(LIMIT_W));
    if wide {
        header = header.child(head("Evidence").w(EVIDENCE_W));
    }

    let mut rows = col()
        .key("proof_table_rows")
        .w_full()
        .min_h(0.0)
        .shrink()
        .scroll(ScrollSpec::default())
        .px(12.0)
        .pb(12.0);
    if s.proof.checks.is_empty() {
        rows = rows.child(empty_note("No checks for this file", p));
    }
    // Whatever needs a person comes first, so a short window never scrolls it out of sight.
    let mut ordered: Vec<(usize, &CheckItem)> = s.proof.checks.iter().enumerate().collect();
    ordered.sort_by_key(|(_, chk)| match chk.severity {
        Severity::Fail => 0,
        Severity::Warn => 1,
        Severity::Pass => 2,
    });
    for (idx, chk) in ordered {
        let face = chk.face.clone();
        let passed = chk.severity == Severity::Pass;
        let mut line =
            list_row(format!("audit_row_{idx}"), false, p)
                .h(row_h)
                .gap(16.0)
                .help(typographic(&chk.detail))
                .on_press(move |st: &mut AppState| {
                    if let Some(face) = &face {
                        st.select_face_by_path(face);
                    }
                })
                .child(severity_glyph(chk.severity, 13.0, p))
                .child(
                    row()
                        .grow(1.0)
                        .min_w(0.0)
                        .gap(12.0)
                        .items_center()
                        .child(text(chk.code.as_str()).w(CODE_W).font(MONO_SMALL).color(
                            if passed {
                                p.text_dim
                            } else {
                                severity_color(chk.severity, p)
                            },
                        ))
                        .child(
                            text(if full_titles {
                                chk.title.clone()
                            } else {
                                check_label(chk, &s.proof.checks)
                            })
                            .font(BODY)
                            .color(p.text)
                            .truncate()
                            .shrink(),
                        ),
                );
        if wide {
            line = line.child(match &chk.face {
                Some(path) => face_path(path, p).w(FACE_W),
                None => text("Whole model").font(META).color(p.text_dim).w(FACE_W),
            });
        }
        line = line
            .child(
                text(typographic(&chk.measured))
                    .w(MEASURED_W)
                    .font(MONO_SMALL)
                    .color(p.text),
            )
            .child(limit_cell(&chk.limit, p).w(LIMIT_W));
        if wide {
            line = line.child(
                text(capitalised(chk.evidence.as_str()))
                    .w(EVIDENCE_W)
                    .font(META)
                    .color(p.text_dim),
            );
        }
        rows = rows.child(line);
    }

    col()
        .key("proof_audit_table")
        .w_full()
        .max_h(frame.content_h() * if frame.compact { 0.40 } else { 0.46 })
        .min_h(0.0)
        .fill(p.bg)
        .border_sides([1.0, 0.0, 0.0, 0.0], p.border)
        .child(pane_header(
            text("Proof audit").font(TITLE).color(p.text),
            text(proof_tally(s)).font(META).color(p.text_dim),
        ))
        .child(header)
        .child(rows)
}

/// Limits that are quantities line up in mono; limits that are sentences read in sans.
fn limit_cell(limit: &str, p: &Palette) -> El {
    let limit = typographic(limit);
    let is_quantity = limit.starts_with(['≤', '≥', '+', 'Ø', '−']);
    text(limit)
        .font(if is_quantity { MONO_SMALL } else { META })
        .color(p.text_muted)
}

fn proof_tally(s: &AppState) -> String {
    let mut parts = vec![format!("{} passed", s.proof.pass_count)];
    if s.proof.warn_count > 0 {
        parts.push(format!("{} to review", s.proof.warn_count));
    }
    if s.proof.fail_count > 0 {
        parts.push(format!("{} failed", s.proof.fail_count));
    }
    parts.join(", ")
}

// ------------------------------------------------------------------------------------------------
// Build It: the plate, the layer, the export, the bill of materials
// ------------------------------------------------------------------------------------------------

fn build_it_tab(s: &AppState, p: &Palette, frame: Frame) -> El {
    let left_w = (frame.content_w() * if frame.compact { 0.52 } else { 0.58 }).round();
    row()
        .key("tab_body_build")
        .grow(1.0)
        .min_h(0.0)
        .min_w(0.0)
        .child(plate_pane(s, p, left_w, frame.content_h()).w(left_w))
        .child(build_summary(s, p, frame).w(0.0).grow(1.0))
}

fn plate_pane(s: &AppState, p: &Palette, width: f32, height: f32) -> El {
    const AXIS: f32 = 30.0;
    const PAD: f32 = 20.0;
    let layer = &s.fab.active_layer;
    let total = layer.total_layers.max(1);
    // Header, axis labels and scrubber take their share; the plate keeps the rest, square.
    let size = (width - PAD * 2.0 - AXIS)
        .min(height - 48.0 - 24.0 - 68.0 - 12.0)
        .max(180.0)
        .floor();
    let [plate_w, plate_h] = s.fab.plate_mm;

    let header = row()
        .w_full()
        .h(48.0)
        .pl(PAD)
        .pr(PAD)
        .items_center()
        .justify_between()
        .child(
            row()
                .gap(12.0)
                .items_baseline()
                .child(measure(&format!("{:.2}", layer.z_mm), "mm", STAT, p))
                .child(
                    text(format!("Layer {} of {total}", layer.layer_index + 1))
                        .font(BODY)
                        .color(p.text_muted),
                ),
        )
        .child(
            text(format!(
                "{} {}, {} overhanging",
                layer.contour_count,
                plural(layer.contour_count, "contour", "contours"),
                match layer.overhang_segments {
                    0 => "none".to_string(),
                    1 => "1 segment".to_string(),
                    n => format!("{n} segments"),
                }
            ))
            .font(META)
            .color(p.text_dim),
        );

    let tick = |v: f32| text(format!("{v:.0}")).font(META_NUM).color(p.text_dim);
    let y_axis = el()
        .w(AXIS)
        .h(size)
        .child(tick(plate_h).pin(None, Some(-1.0), Some(8.0), None))
        .child(tick(plate_h * 0.5).pin(None, Some(size * 0.5 - 7.0), Some(8.0), None));
    let x_axis = el()
        .w(size)
        .h(20.0)
        .ml(AXIS)
        .child(tick(0.0).absolute(0.0, 6.0))
        .child(
            row()
                .pin(Some(0.0), Some(6.0), Some(0.0), None)
                .justify_center()
                .child(tick(plate_w * 0.5)),
        )
        .child(
            text(format!("{plate_w:.0} mm"))
                .font(META)
                .color(p.text_dim)
                .pin(None, Some(6.0), Some(0.0), None),
        );

    let plate = el()
        .key("build_plate")
        .size(size, size)
        .radius(p.rounded(1.0))
        .fill(blend(p.bg, p.panel, if p.is_dark { 0.55 } else { 0.8 }))
        .border(1.0, p.border_strong)
        .child(canvas(plate_shape(s, size, p)).size(size, size))
        .children(loupe(s, size, p));

    let scrub = |key: &'static str, label: &'static str, delta: isize| {
        quiet_button(key, p)
            .h(24.0)
            .w(34.0)
            .center()
            .on_press(move |st: &mut AppState| st.step_layer(delta))
            .child(text(label).font(META_STRONG).color(p.text_muted))
    };
    let scrubber = row()
        .key("layer_scrubber")
        .w_full()
        .h(56.0)
        .pl(PAD)
        .pr(PAD)
        .gap(2.0)
        .items_center()
        .child(scrub("layer_dec_10", "−10", -10))
        .child(scrub("layer_dec_1", "−1", -1))
        .child(row().grow(1.0).min_w(0.0).px(6.0).child(slider(
            "layer_scrubber_track".to_string(),
            SliderLook {
                frac: (layer.layer_index as f32 + 0.5) / total as f32,
                origin: None,
                fill: p.text_muted,
            },
            p,
            AppState::set_layer_frac,
        )))
        .child(scrub("layer_inc_1", "+1", 1))
        .child(scrub("layer_inc_10", "+10", 10))
        .child(
            soft_button("btn_z_section_3d", p)
                .ml(10.0)
                .px(12.0)
                .help("Open this layer as a Z section in the View tab")
                .on_press(AppState::preview_layer_in_3d)
                .child(text("View in 3D").font(META_STRONG).color(p.text)),
        );

    col()
        .key("build_plate_pane")
        .h_full()
        .min_h(0.0)
        .child(header)
        .child(
            col()
                .grow(1.0)
                .min_h(0.0)
                .w_full()
                .center()
                .child(col().child(row().child(y_axis).child(plate)).child(x_axis)),
        )
        .child(scrubber)
}

/// The printed footprint: what the slicer would centre on the plate.
fn printed_bounds(s: &AppState) -> Aabb {
    let mut bounds = Aabb::EMPTY;
    for part in &s.mesh.parts {
        if matches!(part.kind, PartKind::Printed) {
            bounds.include_aabb(part.bounds);
        }
    }
    if bounds.is_valid() {
        bounds
    } else {
        s.mesh.bounds
    }
}

/// Model millimetres to points inside a square viewport centred on the footprint (Y up).
#[derive(Clone, Copy)]
struct PlateMap {
    center: [f32; 2],
    origin: [f32; 2],
    scale: f32,
}

impl PlateMap {
    fn at(self, [x, y]: [f32; 2]) -> [f32; 2] {
        [
            self.origin[0] + (x - self.center[0]) * self.scale,
            self.origin[1] - (y - self.center[1]) * self.scale,
        ]
    }

    /// The footprint rectangle as `[x, y, w, h]`.
    fn rect(self, bounds: &Aabb) -> [f32; 4] {
        let [x0, y1] = self.at([bounds.min.x, bounds.min.y]);
        let [x1, y0] = self.at([bounds.max.x, bounds.max.y]);
        [x0, y0, x1 - x0, y1 - y0]
    }
}

fn plate_shape(s: &AppState, size: f32, p: &Palette) -> Shape {
    let [plate_w, plate_h] = s.fab.plate_mm;
    let (sx, sy) = (size / plate_w.max(1.0), size / plate_h.max(1.0));
    let fine = p.text.alpha(if p.is_dark { 0.035 } else { 0.045 });
    let coarse = p.text.alpha(if p.is_dark { 0.10 } else { 0.12 });
    let mut shape = Shape::new();

    let mut mm = 10.0;
    while mm < plate_w.max(plate_h) {
        let ink = if (mm % 50.0_f32).abs() < 0.1 {
            coarse
        } else {
            fine
        };
        // Snap to pixel centres so every grid line has the same weight.
        let (x, y) = ((mm * sx).floor() + 0.5, (size - mm * sy).floor() + 0.5);
        if mm < plate_w {
            shape = shape.line([x, 0.0], [x, size], 1.0, LineCap::Butt, ink);
        }
        if mm < plate_h {
            shape = shape.line([0.0, y], [size, y], 1.0, LineCap::Butt, ink);
        }
        mm += 10.0;
    }

    let bounds = printed_bounds(s);
    if !bounds.is_valid() {
        return shape;
    }
    let map = PlateMap {
        center: [bounds.center().x, bounds.center().y],
        origin: [size * 0.5, size * 0.5],
        scale: sx,
    };
    let [x, y, w, h] = map.rect(&bounds);
    let foot_ink = if s.fab.fits_plate {
        p.text_muted
    } else {
        p.fail
    };
    shape = dashed_rect(shape, [x - 4.0, y - 4.0, w + 8.0, h + 8.0], foot_ink);
    contours(shape, &s.fab.active_layer.segments, map, 1.4, p)
}

fn dashed_rect(shape: Shape, [x, y, w, h]: [f32; 4], ink: Color) -> Shape {
    shape.stroke_styled(
        vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]],
        true,
        1.0,
        StrokeStyle::new()
            .with_dash_array([4.0, 3.0])
            .with_cap(LineCap::Butt),
        ink,
    )
}

/// The sliced section: a soft even-odd fill, so bores stay open, under crisp outlines.
fn contours(
    mut shape: Shape,
    segments: &[SliceSegment],
    map: PlateMap,
    width: f32,
    p: &Palette,
) -> Shape {
    let loops = chain_loops(segments);
    let mut area = Path::new();
    for (points, closed) in &loops {
        if *closed {
            let pts: Vec<[f32; 2]> = points.iter().map(|pt| map.at(*pt)).collect();
            area = area.polygon(pts);
        }
    }
    shape = shape.fill_path_with(&area, FillRule::EvenOdd, p.accent.alpha(0.16));
    for (points, closed) in loops {
        let pts: Vec<[f32; 2]> = points.into_iter().map(|pt| map.at(pt)).collect();
        shape = shape.stroke_styled(
            pts,
            closed,
            width,
            StrokeStyle::new()
                .with_cap(LineCap::Round)
                .with_join(LineJoin::Round),
            p.accent_ink,
        );
    }
    shape
}

/// Joins loose slice segments end to end. Returns each polyline and whether it closed.
fn chain_loops(segments: &[SliceSegment]) -> Vec<(Vec<[f32; 2]>, bool)> {
    let key = |pt: [f32; 2]| {
        (
            (pt[0] * 200.0).round() as i32,
            (pt[1] * 200.0).round() as i32,
        )
    };
    let mut at: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    for (idx, seg) in segments.iter().enumerate() {
        at.entry(key(seg.a)).or_default().push(idx);
        at.entry(key(seg.b)).or_default().push(idx);
    }
    let mut used = vec![false; segments.len()];
    let mut out = Vec::new();
    for first in 0..segments.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        let start = key(segments[first].a);
        let mut points = vec![segments[first].a, segments[first].b];
        let mut tail = segments[first].b;
        let mut closed = false;
        loop {
            if key(tail) == start {
                closed = points.len() > 3;
                break;
            }
            let next = at
                .get(&key(tail))
                .and_then(|ids| ids.iter().copied().find(|id| !used[*id]));
            let Some(next) = next else { break };
            used[next] = true;
            let seg = &segments[next];
            tail = if key(seg.a) == key(tail) {
                seg.b
            } else {
                seg.a
            };
            points.push(tail);
        }
        if closed {
            points.pop();
        }
        out.push((straighten(points, closed), closed));
    }
    out
}

/// Drops points that sit on a straight run, so an outline strokes as one clean edge instead of a
/// joint at every triangle the slicer crossed.
fn straighten(points: Vec<[f32; 2]>, closed: bool) -> Vec<[f32; 2]> {
    const TOLERANCE_MM: f32 = 0.01;
    let n = points.len();
    if n < 3 {
        return points;
    }
    let mut out: Vec<[f32; 2]> = Vec::with_capacity(n);
    for (i, pt) in points.iter().copied().enumerate() {
        if !closed && (i == 0 || i == n - 1) {
            out.push(pt);
            continue;
        }
        let prev = out.last().copied().unwrap_or(points[(i + n - 1) % n]);
        let next = points[(i + 1) % n];
        let (ax, ay) = (next[0] - prev[0], next[1] - prev[1]);
        let (bx, by) = (pt[0] - prev[0], pt[1] - prev[1]);
        let run = ax.hypot(ay);
        let off_line = if run > 1e-6 {
            (ax * by - ay * bx).abs() / run
        } else {
            f32::MAX
        };
        if off_line > TOLERANCE_MM {
            out.push(pt);
        }
    }
    if out.len() < 3 && closed { points } else { out }
}

/// A magnified detail of the footprint in the empty upper plate. Small parts sit in a few square
/// centimetres of a 256 mm plate, so the plate alone can't show whether a contour is right.
fn loupe(s: &AppState, size: f32, p: &Palette) -> Vec<El> {
    const INSET: f32 = 16.0;
    let bounds = printed_bounds(s);
    if !bounds.is_valid() || !s.fab.fits_plate {
        return Vec::new();
    }
    let plate_scale = size / s.fab.plate_mm[0].max(1.0);
    let (w_mm, h_mm) = (bounds.size().x.max(1.0), bounds.size().y.max(1.0));
    let foot_top = size * 0.5 - h_mm * plate_scale * 0.5 - 4.0;
    let caption = 26.0;
    let room = [size - INSET * 4.0, foot_top - INSET * 3.5 - caption];
    let scale = (room[0] / w_mm).min(room[1] / h_mm).min(plate_scale * 5.0);
    if scale < plate_scale * 1.5 {
        return Vec::new();
    }

    let (w, h) = (
        (w_mm * scale + INSET * 2.0).round(),
        (h_mm * scale + INSET * 1.5 + caption).round(),
    );
    let (left, top) = (((size - w) * 0.5).round(), INSET);
    let map = PlateMap {
        center: [bounds.center().x, bounds.center().y],
        origin: [w * 0.5, INSET + h_mm * scale * 0.5],
        scale,
    };
    let half_foot = w_mm * plate_scale * 0.5 + 4.0;
    let (cx, box_bottom) = (size * 0.5, top + h);
    let leader = p.text.alpha(0.22);
    let leaders = Shape::new()
        .line(
            [left + 8.0, box_bottom],
            [cx - half_foot, foot_top],
            1.0,
            LineCap::Butt,
            leader,
        )
        .line(
            [left + w - 8.0, box_bottom],
            [cx + half_foot, foot_top],
            1.0,
            LineCap::Butt,
            leader,
        );

    let drawing = contours(Shape::new(), &s.fab.active_layer.segments, map, 1.6, p);
    vec![
        canvas(leaders).absolute(0.0, 0.0).size(size, size),
        col()
            .key("layer_loupe")
            .absolute(left, top)
            .size(w, h)
            .radius(p.rounded(1.2))
            .continuous_corners()
            .fill(p.panel)
            .border(1.0, p.border)
            .shadow(6.0, 20.0, p.shadow)
            .child(canvas(drawing).absolute(0.0, 0.0).size(w, h))
            .child(
                row()
                    .pin(Some(12.0), None, Some(12.0), Some(7.0))
                    .justify_between()
                    .items_center()
                    .child(
                        text(format!("Detail {:.1}×", scale / plate_scale))
                            .font(META)
                            .color(p.text_dim),
                    )
                    .child(
                        text(format!("{w_mm:.1} × {h_mm:.1} mm"))
                            .font(MONO_SMALL)
                            .color(p.text_muted),
                    ),
            ),
    ]
}

fn build_summary(s: &AppState, p: &Palette, frame: Frame) -> El {
    let fab = &s.fab;
    let [plate_w, plate_h] = fab.plate_mm;
    let fits = if fab.fits_plate {
        (
            Severity::Pass,
            format!("Fits {plate_w:.0} × {plate_h:.0} mm"),
        )
    } else {
        (
            Severity::Fail,
            format!("Too large for {plate_w:.0} × {plate_h:.0} mm"),
        )
    };
    let time = if fab.print_time_min >= 60 {
        row()
            .gap(6.0)
            .child(measure(
                &(fab.print_time_min / 60).to_string(),
                "h",
                STAT,
                p,
            ))
            .child(measure(
                &(fab.print_time_min % 60).to_string(),
                "min",
                STAT,
                p,
            ))
    } else {
        measure(&fab.print_time_min.to_string(), "min", STAT, p)
    };
    let euros = |v: f32| text(format!("€{v:.2}")).font(STAT).color(p.text);
    let cell = |label: &'static str, value: El| stat(label, value, p).w(0.0).grow(1.0);

    let metrics = col()
        .w_full()
        .gap(16.0)
        .child(
            row()
                .w_full()
                .gap(16.0)
                .child(cell(
                    "Print mass",
                    measure(&format!("{:.1}", fab.print_mass_g), "g", STAT, p),
                ))
                .child(cell("Print time", time))
                .child(cell(
                    "Layer height",
                    measure(&format!("{:.2}", fab.layer_height_mm), "mm", STAT, p),
                )),
        )
        .child(
            row()
                .w_full()
                .gap(16.0)
                .child(cell("Filament", euros(fab.filament_cost_eur)))
                .child(cell("Bought parts", euros(fab.bought_cost_eur)))
                .child(cell("Total", euros(fab.total_cost_eur))),
        );

    let export = |key: &'static str, label: &'static str, help: &'static str, fmt: &'static str| {
        let primary = fmt == "step";
        let button = if primary {
            soft_button(key, p).fill(p.text).hover_brightness(1.08)
        } else {
            soft_button(key, p)
        };
        button
            .w(0.0)
            .grow(if primary { 1.4 } else { 1.0 })
            .h(32.0)
            .help(help)
            .on_press(move |st: &mut AppState| {
                if let Err(err) = st.export_artifact(fmt) {
                    st.status_toast = Some(format!("{label} export failed: {err}"));
                }
            })
            .child(
                text(label)
                    .font(LABEL)
                    .color(if primary { p.bg } else { p.text }),
            )
    };

    col()
        .key("build_summary_pane")
        .h_full()
        .min_h(0.0)
        .min_w(0.0)
        .fill(p.sidebar)
        .scroll(ScrollSpec::default())
        .scroll_edge_fade(18.0)
        .px(if frame.compact { 18.0 } else { 24.0 })
        .pb(24.0)
        .child(
            row()
                .w_full()
                .h(48.0)
                .items_center()
                .justify_between()
                .child(text("Print estimate").font(TITLE).color(p.text))
                .child(
                    row()
                        .gap(6.0)
                        .items_center()
                        .child(severity_glyph(fits.0, 13.0, p))
                        .child(text(fits.1).font(META).color(p.text_muted)),
                ),
        )
        .child(metrics.mt(4.0))
        .child(
            row()
                .w_full()
                .mt(24.0)
                .gap(8.0)
                .child(export(
                    "export_step_btn",
                    "Export STEP",
                    "Exact solid for other CAD tools",
                    "step",
                ))
                .child(export(
                    "export_3mf_btn",
                    "3MF",
                    "Mesh for the slicer",
                    "3mf",
                ))
                .child(export(
                    "export_stl_btn",
                    "STL",
                    "Plain triangle mesh",
                    "stl",
                )),
        )
        .child(bill_of_materials(s, p, frame).mt(28.0))
}

fn bill_of_materials(s: &AppState, p: &Palette, frame: Frame) -> El {
    let [qty_w, mass_w, cost_w] = if frame.compact {
        [24.0, 46.0, 42.0]
    } else {
        [34.0, 56.0, 56.0]
    };
    let num = |value: String, w: f32, ink: Color| {
        text(value)
            .w(w)
            .align(Align::End)
            .font(MONO_SMALL)
            .color(ink)
    };
    let head = |label: &str, w: f32| {
        text(label)
            .w(w)
            .align(Align::End)
            .font(META)
            .color(p.text_dim)
    };

    let mut table = col().key("bom_table").w_full().child(
        row()
            .w_full()
            .pb(8.0)
            .gap(10.0)
            .items_baseline()
            .child(
                text("Bill of materials")
                    .font(TITLE)
                    .color(p.text)
                    .grow(1.0),
            )
            .child(head("Qty", qty_w))
            .child(head("Mass", mass_w))
            .child(head("Cost", cost_w)),
    );
    let mut mass = 0.0;
    for (idx, item) in s.fab.bom.iter().enumerate() {
        mass += item.mass_g;
        table = table.child(
            row()
                .key(format!("bom_row_{idx}"))
                .w_full()
                .py(8.0)
                .gap(10.0)
                .items_center()
                .border_sides([1.0, 0.0, 0.0, 0.0], p.border)
                .child(
                    col()
                        .grow(1.0)
                        .w(0.0)
                        .min_w(0.0)
                        .gap(2.0)
                        .child(text(&item.part_name).font(BODY).color(p.text).wrap())
                        .child(
                            text(format!(
                                "{} · {}",
                                if item.kind == "Printed" {
                                    "Print"
                                } else {
                                    "Buy"
                                },
                                item.spec
                            ))
                            .font(META)
                            .color(p.text_dim)
                            .wrap(),
                        ),
                )
                .child(num(item.qty.to_string(), qty_w, p.text_muted))
                .child(num(format!("{:.1} g", item.mass_g), mass_w, p.text_muted))
                .child(num(format!("€{:.2}", item.est_cost_eur), cost_w, p.text)),
        );
    }
    table.child(
        row()
            .w_full()
            .pt(10.0)
            .gap(10.0)
            .items_baseline()
            .border_sides([1.0, 0.0, 0.0, 0.0], p.border_strong)
            .child(text("Total").font(LABEL).color(p.text).grow(1.0))
            .child(el().w(qty_w))
            .child(num(format!("{mass:.1} g"), mass_w, p.text_muted))
            .child(num(format!("€{:.2}", s.fab.total_cost_eur), cost_w, p.text)),
    )
}

// ------------------------------------------------------------------------------------------------
// Controls
// ------------------------------------------------------------------------------------------------

fn quiet_button(key: impl Into<String>, p: &Palette) -> El {
    quiet(row().key(key.into()).items_center(), p)
}

/// Clickable area with no resting chrome.
fn quiet(content: El, p: &Palette) -> El {
    content
        .radius(p.rounded(1.0))
        .continuous_corners()
        .hover(p.text.alpha(0.06))
        .press(p.text.alpha(0.10))
}

/// Header action: a hairline outline, so it reads as a button beside plain text at rest.
fn ghost_button(key: impl Into<String>, p: &Palette) -> El {
    quiet_button(key, p)
        .h(25.0)
        .px(9.0)
        .gap(6.0)
        .border(1.0, p.border_strong)
}

fn open_editor_button(key: &'static str, labelled: bool, p: &Palette) -> El {
    let mut button = ghost_button(key, p)
        .label("Open in editor")
        .help("Open the file in $VISUAL or $EDITOR")
        .on_press(|st: &mut AppState| st.open_in_editor());
    if labelled {
        button = button.child(text("Open in editor").font(META_STRONG).color(p.text_muted));
    }
    button.child(glyph(Glyph::Open, 11.0, p.text_muted))
}

/// The well a row of [`pill_button`] segments sits in.
fn segmented(key: &'static str, p: &Palette) -> El {
    row()
        .key(key)
        .gap(2.0)
        .padding(2.0)
        .radius(p.rounded(1.25))
        .continuous_corners()
        .fill(p.surface)
}

/// Secondary action: a quiet tonal button.
fn soft_button(key: impl Into<String>, p: &Palette) -> El {
    row()
        .key(key.into())
        .h(27.0)
        .center()
        .radius(p.rounded(1.0))
        .continuous_corners()
        .fill(p.raised)
        .hover(p.text.alpha(0.06))
        .press(p.text.alpha(0.10))
}

/// One segment of a segmented control. The active one lifts off its well; none uses the accent.
fn pill_button(key: impl Into<String>, active: bool, p: &Palette) -> El {
    let pill = row()
        .key(key.into())
        .center()
        .radius(p.rounded(1.0))
        .continuous_corners();
    if active {
        pill.fill(p.raised).shadow(
            1.0,
            3.0,
            p.shadow.alpha(if p.is_dark { 0.30 } else { 0.12 }),
        )
    } else {
        pill.hover(p.text.alpha(0.05)).press(p.text.alpha(0.08))
    }
}

fn hud_button(key: &'static str, active: bool, p: &Palette) -> El {
    let button = row()
        .key(key)
        .h(26.0)
        .center()
        .radius(p.rounded(1.1))
        .continuous_corners();
    if active {
        button.fill(p.text.alpha(0.11)).hover(p.text.alpha(0.04))
    } else {
        button.hover(p.text.alpha(0.07)).press(p.text.alpha(0.12))
    }
}

/// Floating glass over the viewport: blurred, lit along the top rim, softly shadowed. It takes
/// its own pointer input, so working a control never orbits the model underneath.
fn floating(content: El, p: &Palette) -> El {
    let (fill, rim) = if p.is_dark {
        (0.78, [0.13, 0.05])
    } else {
        (0.80, [0.05, 0.10])
    };
    content
        .fill(p.panel.alpha(fill))
        .backdrop_blur(18.0)
        .continuous_corners()
        .border_gradient(1.0, p.text.alpha(rim[0]), p.text.alpha(rim[1]))
        .shadow(1.0, 2.0, p.shadow.alpha(0.18))
        .shadow(8.0, 28.0, p.shadow)
        .cursor(Cursor::Default)
        .on_drag(|_: &mut AppState, _: &mut Drag, _: &mut Tx| {})
        .on_wheel(|_: &mut AppState, _: WheelEvent, _: &mut Tx| true)
}

fn hud(p: &Palette) -> El {
    floating(
        row()
            .h(34.0)
            .px(4.0)
            .gap(2.0)
            .items_center()
            .radius(p.rounded(1.6)),
        p,
    )
}

fn nudge(key: String, icon: Glyph, p: &Palette, action: impl Fn(&mut AppState) + 'static) -> El {
    let label = if icon == Glyph::Plus {
        "Increase"
    } else {
        "Decrease"
    };
    quiet_button(key, p)
        .size(20.0, 20.0)
        .center()
        .label(label)
        .on_press(move |st: &mut AppState| action(st))
        .child(glyph(icon, 12.0, p.text_dim))
}

struct SliderLook {
    frac: f32,
    /// Where the value started, marked on the track once it has moved.
    origin: Option<f32>,
    fill: Color,
}

/// A 3 pt track with a round thumb and a full-height hit area.
fn slider(
    key: String,
    look: SliderLook,
    p: &Palette,
    set: impl Fn(&mut AppState, f32) + 'static,
) -> El {
    const THUMB: f32 = 11.0;
    const TRACK: f32 = 3.0;
    let frac = look.frac.clamp(0.0, 1.0);
    let (origin, fill) = (look.origin.map(|o| o.clamp(0.0, 1.0)), look.fill);
    let rail = p.text.alpha(if p.is_dark { 0.13 } else { 0.15 });
    let (knob, rim) = if p.is_dark {
        (p.text, p.shadow.alpha(0.55))
    } else {
        (p.panel, p.text.alpha(0.32))
    };
    let notch = p.text_muted;

    canvas_with(move |[w, h], _scale| {
        let travel = (w - THUMB).max(1.0);
        let (x, y) = (THUMB * 0.5 + travel * frac, h * 0.5);
        let mut shape = Shape::new()
            .rounded_rect([0.0, y - TRACK * 0.5, w, TRACK], TRACK * 0.5, rail)
            .rounded_rect([0.0, y - TRACK * 0.5, x, TRACK], TRACK * 0.5, fill);
        if let Some(origin) = origin {
            let ox = THUMB * 0.5 + travel * origin;
            shape = shape.rounded_rect([ox - 0.75, y - 5.0, 1.5, 10.0], 0.75, notch);
        }
        let disc = |shape: Shape, grow: f32, dy: f32, ink: Color| {
            let d = THUMB + grow;
            shape.rounded_rect([x - d * 0.5, y - d * 0.5 + dy, d, d], d * 0.5, ink)
        };
        shape = disc(shape, 3.0, 0.8, rim.alpha(0.14));
        shape = disc(shape, 1.4, 0.2, rim);
        disc(shape, 0.0, 0.0, knob)
    })
    .key(key)
    .grow(1.0)
    .min_w(0.0)
    .w_full()
    .h(20.0)
    .cursor(Cursor::Pointer)
    .on_drag(move |st: &mut AppState, d: &mut Drag, _tx: &mut Tx| {
        if d.w > THUMB && !d.cancelled() {
            set(st, ((d.x - THUMB * 0.5) / (d.w - THUMB)).clamp(0.0, 1.0));
        }
    })
}

/// A full-width list row with inset highlight.
fn list_row(key: String, active: bool, p: &Palette) -> El {
    let item = row()
        .key(key)
        .w_full()
        .px(8.0)
        .gap(8.0)
        .items_center()
        .radius(p.rounded(1.1))
        .continuous_corners()
        .press(p.text.alpha(0.08));
    if active {
        item.fill(p.surface_hover)
    } else {
        item.hover(p.text.alpha(0.045))
    }
}

fn pane_header(title: El, trailing: El) -> El {
    row()
        .w_full()
        .h(44.0)
        .px(20.0)
        .items_center()
        .justify_between()
        .child(title)
        .child(trailing)
}

fn section_text(title: &str, p: &Palette) -> El {
    text(title.to_uppercase()).font(SECTION).color(p.text_dim)
}

fn section_label(title: &str, trailing: Option<String>, p: &Palette) -> El {
    let label = row()
        .w_full()
        .h(22.0)
        .px(8.0)
        .items_center()
        .justify_between()
        .child(section_text(title, p));
    match trailing {
        Some(value) => label.child(text(value).font(META_NUM).color(p.text_dim)),
        None => label,
    }
}

fn empty_note(message: &str, p: &Palette) -> El {
    text(message)
        .font(NOTE)
        .color(p.text_dim)
        .wrap()
        .w_full()
        .px(8.0)
        .py(4.0)
}

fn hairline(p: &Palette) -> El {
    el().w_full().h(1.0).fill(p.border)
}

fn fact(label: &'static str, value: El, p: &Palette) -> El {
    row()
        .w_full()
        .items_center()
        .justify_between()
        .gap(12.0)
        .child(text(label).font(META).color(p.text_dim))
        .child(value)
}

fn quantity(value: String, ink: Color) -> El {
    text(value).font(MONO).color(ink)
}

// ------------------------------------------------------------------------------------------------
// Glyphs
// ------------------------------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum Glyph {
    Check,
    Warn,
    Fail,
    Explode,
    Section,
    Edges,
    Grid,
    Plus,
    Minus,
    Close,
    Open,
}

/// Line icons on a 16-unit grid, drawn as vectors so they stay crisp at any scale factor.
fn glyph(icon: Glyph, size: f32, ink: Color) -> El {
    let style = || {
        StrokeStyle::new()
            .with_cap(LineCap::Round)
            .with_join(LineJoin::Round)
    };
    let stroke = |shape: Shape, points: &[[f32; 2]], closed: bool, width: f32| {
        shape.stroke_styled(points.to_vec(), closed, width, style(), ink)
    };
    let mut shape = Shape::new();
    match icon {
        Glyph::Check => {
            shape = stroke(shape, &[[3.4, 8.4], [6.6, 11.6], [12.8, 4.8]], false, 1.7);
        }
        Glyph::Warn => {
            shape = stroke(shape, &[[8.0, 2.6], [14.2, 13.2], [1.8, 13.2]], true, 1.5);
            shape = shape
                .line([8.0, 6.6], [8.0, 9.2], 1.5, LineCap::Round, ink)
                .rounded_rect([7.1, 10.5, 1.8, 1.8], 0.9, ink);
        }
        Glyph::Fail => {
            shape = shape.rounded_rect([1.2, 1.2, 13.6, 13.6], 6.8, ink.alpha(0.22));
            shape = shape
                .line([5.4, 5.4], [10.6, 10.6], 1.8, LineCap::Round, ink)
                .line([10.6, 5.4], [5.4, 10.6], 1.8, LineCap::Round, ink);
        }
        Glyph::Explode => {
            // Two halves drifting apart along one axis.
            shape = stroke(shape, &[[3.0, 5.6], [8.0, 2.6], [13.0, 5.6]], false, 1.3);
            shape = stroke(shape, &[[3.0, 10.4], [8.0, 13.4], [13.0, 10.4]], false, 1.3);
            shape = shape.line([5.4, 8.0], [10.6, 8.0], 1.3, LineCap::Round, ink);
        }
        Glyph::Section => {
            // A block with its cut half filled.
            shape = shape.rect([8.0, 3.2, 4.8, 9.6], ink.alpha(0.38));
            shape = stroke(
                shape,
                &[[3.2, 3.2], [12.8, 3.2], [12.8, 12.8], [3.2, 12.8]],
                true,
                1.3,
            );
            shape = shape.line([8.0, 1.2], [8.0, 14.8], 1.3, LineCap::Round, ink);
        }
        Glyph::Edges => {
            shape = stroke(
                shape,
                &[
                    [8.0, 2.0],
                    [13.4, 5.0],
                    [13.4, 11.0],
                    [8.0, 14.0],
                    [2.6, 11.0],
                    [2.6, 5.0],
                ],
                true,
                1.3,
            );
            shape = stroke(shape, &[[2.6, 5.0], [8.0, 8.0], [13.4, 5.0]], false, 1.3);
            shape = shape.line([8.0, 8.0], [8.0, 14.0], 1.3, LineCap::Round, ink);
        }
        Glyph::Grid => {
            for at in [3.0, 8.0, 13.0] {
                shape = shape
                    .line([at, 2.4], [at, 13.6], 1.2, LineCap::Round, ink)
                    .line([2.4, at], [13.6, at], 1.2, LineCap::Round, ink);
            }
        }
        Glyph::Plus | Glyph::Minus => {
            shape = shape.line([3.4, 8.0], [12.6, 8.0], 1.5, LineCap::Round, ink);
            if icon == Glyph::Plus {
                shape = shape.line([8.0, 3.4], [8.0, 12.6], 1.5, LineCap::Round, ink);
            }
        }
        Glyph::Open => {
            shape = shape.line([4.4, 11.6], [11.2, 4.8], 1.5, LineCap::Round, ink);
            shape = stroke(shape, &[[5.6, 4.4], [11.6, 4.4], [11.6, 10.4]], false, 1.5);
        }
        Glyph::Close => {
            shape = shape
                .line([4.2, 4.2], [11.8, 11.8], 1.5, LineCap::Round, ink)
                .line([11.8, 4.2], [4.2, 11.8], 1.5, LineCap::Round, ink);
        }
    }
    canvas(shape.view_box(16.0, 16.0)).size(size, size)
}

/// Results differ by shape as well as colour, so they read without colour vision.
fn severity_glyph(severity: Severity, size: f32, p: &Palette) -> El {
    let (icon, label) = match severity {
        Severity::Pass => (Glyph::Check, "Pass"),
        Severity::Warn => (Glyph::Warn, "Warning"),
        Severity::Fail => (Glyph::Fail, "Fail"),
    };
    glyph(icon, size, severity_color(severity, p)).label(label)
}

fn severity_color(severity: Severity, p: &Palette) -> Color {
    match severity {
        Severity::Pass => p.pass,
        Severity::Warn => p.warn,
        Severity::Fail => p.fail,
    }
}

fn rgb_f32_to_color([r, g, b]: [f32; 3]) -> Color {
    let byte = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
    Color::srgb_u8(byte(r), byte(g), byte(b))
}

// ------------------------------------------------------------------------------------------------
// Words and numbers
// ------------------------------------------------------------------------------------------------

fn selected_face(s: &AppState) -> Option<&FaceMeta> {
    s.selected_face.and_then(|id| s.mesh.face_by_id(id))
}

fn surface_name(kind: SurfaceKind) -> (&'static str, Option<f32>) {
    match kind {
        SurfaceKind::Plane => ("Plane", None),
        SurfaceKind::Cylinder { radius, .. } => ("Cylinder", Some(radius * 2.0)),
        SurfaceKind::Cone => ("Cone", None),
        SurfaceKind::Sphere { radius } => ("Sphere", Some(radius * 2.0)),
        SurfaceKind::Torus { major_radius, .. } => ("Torus", Some(major_radius * 2.0)),
        SurfaceKind::Freeform => ("Freeform", None),
    }
}

fn check_name(code: DiagnosticCode) -> &'static str {
    match code {
        DiagnosticCode::Unit => "Units",
        DiagnosticCode::Ref => "References",
        DiagnosticCode::Solid => "Watertight",
        DiagnosticCode::Fit => "Fit",
        DiagnosticCode::Cal => "Calibration",
        DiagnosticCode::Clash => "Clearance",
        DiagnosticCode::Wall => "Wall",
        DiagnosticCode::Overhang => "Overhang",
        DiagnosticCode::Retain => "Retention",
        DiagnosticCode::Stale => "Freshness",
        DiagnosticCode::Approx => "Approximation",
    }
}

/// Short name for a check, qualified by its face when the same kind of check appears twice.
fn check_label(chk: &CheckItem, all: &[CheckItem]) -> String {
    let name = check_name(chk.code);
    let repeated = all.iter().filter(|c| c.code == chk.code).count() > 1;
    match (&chk.face, repeated) {
        (Some(face), true) => {
            let leaf = face.rsplit('.').next().unwrap_or(face).replace('_', " ");
            format!("{} {}", capitalised(&leaf), name.to_lowercase())
        }
        _ => name.to_string(),
    }
}

fn capitalised(word: &str) -> String {
    let mut chars = word.chars();
    match chars.next() {
        Some(first) => first.to_uppercase().chain(chars).collect(),
        None => String::new(),
    }
}

fn plural<'a>(count: usize, one: &'a str, many: &'a str) -> &'a str {
    if count == 1 { one } else { many }
}

/// Sets engine strings properly: real minus signs, spelled-out ranges and dates.
fn typographic(raw: &str) -> String {
    let words: Vec<String> = raw
        .split(' ')
        .map(|word| {
            let bare = word.trim_end_matches([',', '.', ';', ')']);
            if is_iso_date(bare) {
                return format!("{}{}", pretty_date(bare), &word[bare.len()..]);
            }
            let ranged = match word.split_once("..") {
                Some((from, to)) if !from.is_empty() && !to.is_empty() => {
                    format!("{from} to {to}")
                }
                _ => word.to_string(),
            };
            let mut out = String::with_capacity(ranged.len() + 2);
            let chars: Vec<char> = ranged.chars().collect();
            for (i, ch) in chars.iter().enumerate() {
                let opens = i == 0 || matches!(chars[i - 1], '(' | ' ' | '±');
                let numeric = chars.get(i + 1).is_some_and(char::is_ascii_digit);
                out.push(if *ch == '-' && opens && numeric {
                    '−'
                } else {
                    *ch
                });
            }
            out
        })
        .collect();
    words.join(" ")
}

fn is_iso_date(word: &str) -> bool {
    let b = word.as_bytes();
    b.len() == 10
        && b.iter().enumerate().all(|(i, c)| {
            if i == 4 || i == 7 {
                *c == b'-'
            } else {
                c.is_ascii_digit()
            }
        })
}

/// `2026-12-20` → `20 Dec 2026`; anything else comes back unchanged.
fn pretty_date(iso: &str) -> String {
    const MONTHS: [&str; 12] = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    if !is_iso_date(iso) {
        return iso.to_string();
    }
    let month = iso[5..7]
        .parse::<usize>()
        .ok()
        .and_then(|m| MONTHS.get(m.wrapping_sub(1)));
    match month {
        Some(month) => format!("{} {month} {}", iso[8..].trim_start_matches('0'), &iso[..4]),
        None => iso.to_string(),
    }
}

/// Everything up to and including the first number and its unit: `Ø4.00 mm printed` → `Ø4.00 mm`.
fn leading_quantity(measured: &str) -> String {
    let mut out: Vec<&str> = Vec::new();
    let mut seen_number = false;
    for word in measured.split(' ') {
        if seen_number && (word.starts_with('(') || word == "·") {
            break;
        }
        out.push(word);
        if seen_number {
            break;
        }
        seen_number = word.chars().any(|c| c.is_ascii_digit());
        if seen_number && word.ends_with(['°', '×', '%']) {
            break;
        }
    }
    out.join(" ")
}

/// The fullest form of a measurement that fits `budget` points, dropping whole trailing facts
/// rather than cutting a number in half.
fn fit_measure(raw: &str, size: f32, budget: f32) -> String {
    let full = typographic(raw);
    let fits = |s: &str| s.chars().count() as f32 * size * MONO_ADVANCE <= budget;
    let before_note = full.split(" (").next().unwrap_or(&full).to_string();
    let first_fact = before_note
        .split(" · ")
        .next()
        .unwrap_or(&before_note)
        .to_string();
    let quantity = leading_quantity(&first_fact);
    [full, before_note, first_fact]
        .into_iter()
        .find(|s| fits(s))
        .unwrap_or(quantity)
}

/// `1234.5` → `1 234.5`, with a thin space so digits still align.
fn thousands(value: f32, decimals: usize) -> String {
    let plain = format!("{value:.decimals$}");
    let (whole, rest) = match plain.find('.') {
        Some(dot) => plain.split_at(dot),
        None => (plain.as_str(), ""),
    };
    let digits: Vec<char> = whole.chars().collect();
    let mut out = String::new();
    for (i, ch) in digits.iter().enumerate() {
        let left = digits.len() - i;
        if i > 0 && left.is_multiple_of(3) && digits[i - 1].is_ascii_digit() {
            out.push('\u{202f}');
        }
        out.push(*ch);
    }
    out + rest
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::theme::ThemePreset;
    use rune::{Env, Runtime};

    fn desk(sample: usize, size: (f32, f32), setup: impl Fn(&mut AppState)) -> Runtime<AppState> {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        setup(&mut state);
        let mut rt = Runtime::new(state, view, size, Env::new(true, 1.0));
        rt.frame(0.0);
        if let Some((rect, _)) = rt.presented("cad_viewport") {
            rt.update(|st, tx| {
                st.set_viewport_rect(rect);
                tx.settle();
            });
        }
        rt.frame(0.016);
        rt
    }

    fn center(rt: &Runtime<AppState>, key: &str) -> [f32; 2] {
        let ([x, y, w, h], _) = rt
            .presented(key)
            .unwrap_or_else(|| panic!("'{key}' is on screen"));
        [x + w * 0.5, y + h * 0.5]
    }

    fn drag(rt: &mut Runtime<AppState>, from: [f32; 2], to: [f32; 2]) {
        rt.pointer_move(from[0], from[1]);
        rt.pointer_down(from[0], from[1]);
        rt.pointer_move((from[0] + to[0]) * 0.5, (from[1] + to[1]) * 0.5);
        rt.pointer_move(to[0], to[1]);
        rt.pointer_up(to[0], to[1]);
        rt.frame(0.016);
    }

    fn camera(rt: &Runtime<AppState>) -> String {
        format!("{:?}", rt.state.viewport.lock().expect("viewport").camera)
    }

    #[test]
    fn floating_controls_work_and_shield_the_model_behind_them() {
        let mut rt = desk(0, (1280.0, 800.0), |st| {
            st.select_face_by_path("housing.seat");
        });

        let at = center(&rt, "mode_dfm");
        drag(&mut rt, at, at);
        assert!(rt.state.render_mode() == RenderMode::DfmOverhang);
        let at = center(&rt, "toggle_section");
        drag(&mut rt, at, at);
        assert!(rt.state.section_axis() != SectionAxis::None);

        let before = camera(&rt);
        let sheet = center(&rt, "selected_face_card");
        drag(&mut rt, sheet, [sheet[0] - 60.0, sheet[1] + 20.0]);
        rt.wheel(sheet[0], sheet[1], 40.0);
        rt.frame(0.016);
        assert_eq!(camera(&rt), before, "the sheet keeps input to itself");

        let stage = center(&rt, "cad_viewport");
        drag(&mut rt, stage, [stage[0] + 60.0, stage[1] + 20.0]);
        assert_ne!(camera(&rt), before, "the open stage still orbits");
    }

    #[test]
    fn dragging_a_parameter_offers_keep_and_reset_withdraws_it() {
        let mut rt = desk(0, (1280.0, 800.0), |_| {});
        assert!(rt.presented("btn_keep_edits").is_none());

        let ([x, y, w, h], _) = rt.presented("param_slider_1").expect("slider");
        let mid = y + h * 0.5;
        drag(&mut rt, [x + w * 0.5, mid], [x + w - 1.0, mid]);
        let spec = rt.state.doc.params[1].clone();
        assert!((rt.state.param_value(&spec.name) - spec.max).abs() < 1e-3);
        assert!(rt.presented("btn_keep_edits").is_some());

        let at = center(&rt, "btn_reset_edits");
        drag(&mut rt, at, at);
        assert!(!rt.state.has_unsaved_edits());
        // The button may still be fading out, but it is no longer part of the rail.
        let offered = rt
            .elements()
            .iter()
            .any(|e| e.key.as_deref() == Some("btn_keep_edits") && !e.exiting);
        assert!(!offered);
    }

    #[test]
    fn every_parameter_and_label_stays_inside_the_window() {
        for sample in 0..3 {
            for size in [(960.0, 640.0), (1160.0, 720.0), (1280.0, 800.0)] {
                for tab in Tab::ALL {
                    let rt = desk(sample, size, |st| {
                        st.tab = tab;
                        let spec = st.doc.params[0].clone();
                        st.set_param(&spec.name, spec.max);
                    });
                    for item in rt.elements() {
                        let Some(shown) = item.text else { continue };
                        let [x, _, w, _] = item.rect;
                        assert!(
                            !item.text_cut,
                            "{shown:?} is cut off at {size:?} in {}",
                            tab.label()
                        );
                        assert!(
                            x >= -0.5 && x + w <= size.0 + 0.5,
                            "{shown:?} leaves the window at {size:?} in {}",
                            tab.label()
                        );
                    }
                    if tab == Tab::View {
                        for idx in 0..rt.state.doc.params.len() {
                            let key = format!("param_inc_{idx}");
                            let ([x, y, w, h], _) = rt.presented(&key).expect("stepper");
                            assert!(x + w <= size.0 && y + h <= size.1, "{key} at {size:?}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn rules_without_a_check_never_read_as_a_pass() {
        let state = AppState::new_with_sample(0, ThemePreset::Graphite);
        assert_eq!(must_result("must recycle(housing)", &state).severity, None);
        assert_eq!(
            must_result("must watertight(housing)", &state).severity,
            Some(Severity::Pass)
        );
    }

    #[test]
    fn engine_strings_are_set_properly() {
        assert_eq!(typographic("+0.04..+0.24 mm"), "+0.04 to +0.24 mm");
        assert_eq!(
            typographic("shrink -0.14 mm · 2026-12-20"),
            "shrink −0.14 mm · 20 Dec 2026"
        );
        assert_eq!(typographic("608-2RS seat"), "608-2RS seat");
        assert_eq!(typographic("Ø22.06 mm (-0.19 mm)"), "Ø22.06 mm (−0.19 mm)");
    }

    #[test]
    fn measurements_shorten_to_whole_facts() {
        let raw = "Ø22.06 mm (+0.06 mm)";
        assert_eq!(fit_measure(raw, 10.0, 400.0), raw);
        assert_eq!(fit_measure(raw, 10.0, 80.0), "Ø22.06 mm");
        assert_eq!(fit_measure("Ø4.00 mm printed", 10.0, 60.0), "Ø4.00 mm");
        assert_eq!(fit_measure("4 parts · 27.9 cm³", 10.0, 60.0), "4 parts");
        assert_eq!(fit_measure("87° max", 10.0, 20.0), "87°");
    }

    #[test]
    fn slice_segments_chain_into_closed_loops() {
        let corners = [[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [0.0, 5.0]];
        // Shuffled and partly reversed, as a slicer emits them.
        let seg = |a: usize, b: usize| SliceSegment {
            a: corners[a],
            b: corners[b],
        };
        let loops = chain_loops(&[seg(0, 1), seg(3, 2), seg(1, 2), seg(3, 0)]);
        assert_eq!(loops.len(), 1);
        assert!(loops[0].1, "the four sides close");
        assert_eq!(loops[0].0.len(), 4);
    }

    #[test]
    fn declared_safety_factor_is_read_from_the_rule() {
        assert_eq!(
            parse_safety_factor("must hold 18 N snap on latch.lip, safety_factor: 1.8"),
            Some(1.8)
        );
        assert_eq!(parse_safety_factor("must wall >= 1.6 mm"), None);
    }

    fn inside(rt: &Runtime<AppState>, key: &str, pane: &str) -> bool {
        let rect = |key: &str| rt.presented(key).map(|(rect, _)| rect);
        let (Some([_, y, _, h]), Some([_, top, _, height])) = (rect(key), rect(pane)) else {
            return false;
        };
        y >= top - 0.5 && y + h <= top + height + 0.5
    }

    #[test]
    fn the_whole_sidebar_fits_a_default_window() {
        for sample in 0..3 {
            let rt = desk(sample, (1280.0, 800.0), |_| {});
            let pins = rt.state.sidecar.pins.len();
            assert!(pins > 0);
            for idx in 0..pins {
                assert!(
                    inside(&rt, &format!("pin_row_{idx}"), "sidebar_scroll"),
                    "pin {idx} of sample {sample} is cut off"
                );
            }
        }
    }

    #[test]
    fn identical_hardware_shares_a_row_and_one_switch() {
        let mut rt = desk(2, (1280.0, 800.0), |_| {});
        let rows = part_rows(&rt.state);
        assert_eq!(rows.iter().map(Vec::len).collect::<Vec<_>>(), [1, 1, 4, 4]);
        assert_eq!(part_row_name(&rt.state, &rows[2]), "screws");
        assert_eq!(part_row_name(&rt.state, &rows[0]), "enclosure_body");

        let at = center(&rt, "part_row_2");
        drag(&mut rt, at, at);
        assert!(rows[2].iter().all(|&i| rt.state.is_part_hidden(i)));
        assert!(!rt.state.is_part_hidden(rows[3][0]));
    }

    #[test]
    fn a_named_face_leads_to_its_line_and_back() {
        // Short enough that both lists have to scroll.
        let mut rt = desk(2, (1160.0, 520.0), |st| st.tab = Tab::Code);
        let settle = |rt: &mut Runtime<AppState>| {
            for _ in 0..90 {
                rt.frame(0.016);
            }
        };

        let buy = rt.state.doc.bought.iter().find(|b| b.name == "screws");
        let buy = buy.expect("screws are declared").line;
        let at = center(&rt, &format!("code_ln_{}", rt.state.doc.params[0].line));
        drag(&mut rt, at, at);
        settle(&mut rt);
        assert!(rt.state.selected_face.is_some());

        rt.update(|st, tx| {
            st.select_code_line(buy);
            reveal_face_row(st, tx, true);
            reveal_code_line(st, tx, true);
        });
        settle(&mut rt);
        let row = rt
            .state
            .mesh
            .faces
            .iter()
            .position(|f| Some(f.face_id) == rt.state.selected_face);
        let row = format!("face_dir_{}", row.expect("a face answers the buy line"));
        assert!(
            inside(&rt, &row, "face_dir_scroll"),
            "the face row is in view"
        );
        assert!(inside(&rt, &format!("code_ln_{buy}"), "code_scroll"));

        // Clicking a face stays in the Code tab, and leaves the changes list to show its line.
        rt.update(|st, _| st.show_code_diff(true));
        rt.frame(0.016);
        let at = center(&rt, &row);
        drag(&mut rt, at, at);
        settle(&mut rt);
        assert!(rt.state.tab == Tab::Code && !rt.state.code_show_diff);
        let line = rt.state.highlighted_code_line.expect("a defining line");
        assert!(inside(&rt, &format!("code_ln_{line}"), "code_scroll"));
    }

    #[test]
    fn source_errors_are_taken_apart() {
        assert_eq!(
            SourceError::read("#UNIT! line 2: missing unit on `param bore_d`"),
            SourceError {
                code: Some("#UNIT!"),
                line: Some(2),
                message: "missing unit on `param bore_d`",
            }
        );
        assert_eq!(
            SourceError::read("failed to read a.parts: gone"),
            SourceError {
                code: None,
                line: None,
                message: "failed to read a.parts: gone",
            }
        );
    }

    #[test]
    fn a_changed_number_is_marked_whole() {
        let old = "param pitch  = 54.0 mm  in 32.0..72.0";
        let new = "param pitch  = 52.5 mm  in 32.0..72.0";
        let (was, is) = edited_range(old, new).expect("a small edit");
        assert_eq!((&old[was], &new[is]), ("54.0", "52.5"));
        assert_eq!(edited_range("name = \"Ø\"", "must wall >= 1.6 mm"), None);
    }

    #[test]
    fn changes_are_summed_up_in_words() {
        let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
        state.set_render_mode(RenderMode::SpatialDiff);
        assert_eq!(change_figures(&state), "Matches the kept file");
        state.set_param("pitch", 62.0);
        assert_eq!(change_figures(&state), "IoU 93.7% · 2 bores shifted");
    }
}
