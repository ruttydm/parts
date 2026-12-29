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

use crate::multiphysics;
use crate::state::{AppState, CodeDiffBase, CodeDiffLine, DiffLineKind, PhysicsRule, Tab};
use crate::theme::{Palette, ToolpathInks, blend};
use parts_fab::{
    BedExclusionZone, BomRow, CncPostProcessor, InfillPattern, LayerToolpath,
    OrientationRecommendation, PlatePlacement, SeamStyle, SliceSegment, SupportStyle,
    ToolpathKind, ToolpathMove,
};
use parts_geom::{Aabb, DiffTag, FaceMeta, PartInstance, PartKind, SurfaceKind};
use parts_lang::{ModelKind, PartDoc, UseTarget};
use parts_proof::{CheckItem, DiagnosticCode, Severity};
use parts_sim::PrintOrientation;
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
/// The one figure a floating readout is about.
const FIGURE: TextStyle = TextStyle::new(13.0, 600.0).mono().features("'tnum' 1");
const MONO_SMALL: TextStyle = TextStyle::new(10.5, 400.0).mono().features("'tnum' 1");
const CODE_LINE_H: f32 = 21.0;
const CODE: TextStyle = TextStyle::new(11.5, 400.0).mono().lh(CODE_LINE_H);
/// Where diff text starts, after two line-number columns and the sign.
const DIFF_TEXT_X: f32 = 94.0;

const TOP_BAR_H: f32 = 42.0;
const STATUS_BAR_H: f32 = 26.0;
/// What the fullest test bench needs, from its title down to the scale under both safety factors.
const BENCH_H: f32 = 514.0;
/// Label column shared by the slicer settings, so their controls start on one line.
const SETTING_LABEL_W: f32 = 66.0;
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

    /// Height the proof audit may take in the Try It tab. Its rows scroll, so it gives way until
    /// the bench beside the viewport shows both safety factors and the physics under them.
    fn audit_h(self) -> f32 {
        let h = self.content_h();
        let most = h * if self.compact { 0.40 } else { 0.46 };
        (h - BENCH_H).clamp(h * 0.25, most)
    }

    fn bench_w(self) -> f32 {
        if self.compact { 320.0 } else { 384.0 }
    }

    /// The Try It bench closes up before it scrolls: first its gaps, then its secondary words.
    fn bench_gap(self) -> f32 {
        match self.content_h() {
            h if h >= 700.0 => 10.0,
            h if h >= 600.0 => 8.0,
            _ => 6.0,
        }
    }

    fn short(self) -> bool {
        self.content_h() < 600.0
    }

    /// Width of the plate in the Build It tab; the summary beside it takes the rest.
    fn plate_w(self) -> f32 {
        (self.content_w() * if self.compact { 0.52 } else { 0.58 }).round()
    }

    /// Side padding of the Build It summary and the Try It bench.
    fn summary_pad(self) -> f32 {
        if self.compact { 18.0 } else { 24.0 }
    }
}

pub fn handle_key(s: &mut AppState, ev: &KeyEvent, _tx: &mut Tx) -> bool {
    if ev.mods.cmd || ev.mods.ctrl || ev.mods.alt {
        return false;
    }
    match &ev.key {
        Key::Escape => {
            if s.caliper_mode || s.caliper_measurement.is_some() {
                s.clear_caliper();
                s.caliper_mode = false;
                return true;
            }
            if s.selected_face.is_some() {
                s.select_face(None);
                return true;
            }
            false
        }
        Key::Text(ch) => match ch.as_str() {
            "1" => {
                s.set_tab(Tab::View);
                true
            }
            "2" => {
                s.set_tab(Tab::Code);
                true
            }
            "3" => {
                s.set_tab(Tab::TryIt);
                true
            }
            "4" => {
                s.set_tab(Tab::BuildIt);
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
            "f" | "F" => {
                let next = if s.render_mode() == RenderMode::FeaStress {
                    RenderMode::Shaded
                } else {
                    RenderMode::FeaStress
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
            "m" | "M" => {
                s.toggle_caliper_mode();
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
                .on_press(move |st: &mut AppState| st.set_tab(tab))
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
        .on_press(|st: &mut AppState| st.set_tab(Tab::TryIt))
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
        .pt(3.0)
        .pb(4.0)
        .gap(4.0)
        .child(models_section(s, p))
        .child(parts_section(s, p, frame))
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
        (
            "Geared Compliant Latch".to_string(),
            "geared-latch.parts".to_string(),
        ),
        (
            "Precision CNC Servo Bracket".to_string(),
            "servo-bracket.parts".to_string(),
        ),
        (
            "Forced-Air Robotic Actuator Pod".to_string(),
            "actuator-pod.parts".to_string(),
        ),
        (
            "Rover Joint Actuator v3".to_string(),
            "rover-actuator.parts".to_string(),
        ),
    ];
    if let Some(ext) = &s.external_path {
        let name = ext
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("model.parts");
        models.push((name.to_string(), "Opened file".to_string()));
    }

    // Rows share the 22-point step of the part rows below. Only the open model spends a second
    // line on its file name, so a longer list never pushes the pins out of a default window.
    let mut sec = col().gap(1.0).child(section_label("Models", None, p));
    for (idx, (title, file)) in models.into_iter().enumerate() {
        let active = s.active_sample == idx;
        let mut lines = col().grow(1.0).min_w(0.0).child(
            text(title)
                .font(LABEL)
                .color(if active { p.text } else { p.text_muted })
                .truncate_middle(),
        );
        let mut line = list_row(format!("model_pick_{idx}"), active, p)
            .min_h(if active { 22.0 } else { 17.0 })
            .on_press(move |st: &mut AppState| st.switch_model(idx));
        if active {
            lines = lines.child(text(file).font(META).color(p.text_dim).truncate_middle());
            line = line.py(1.0);
        } else {
            line = line.help(file);
        }
        sec = sec.child(line.child(lines));
    }
    sec
}

fn parts_section(s: &AppState, p: &Palette, frame: Frame) -> El {
    let mut sec = col().gap(1.0).child(
        section_label("Parts", Some(format!("{:.1} g", s.mesh.total_mass_g)), p)
            .help("Solid mass, before infill"),
    );
    if s.mesh.parts.is_empty() {
        return sec.child(empty_note("No solid loaded", p));
    }
    let rows = part_rows(s);
    // A long list closes up to the step of the models above it, so the checks stay in view.
    let row_h = if rows.len() > 14 { 18.0 } else { 22.0 };
    for members in rows {
        let first = &s.mesh.parts[members[0]];
        let hidden = members.iter().all(|&i| s.is_part_hidden(i));
        let kind = if hidden {
            "Hidden"
        } else {
            Process::of_part_in_doc(first, &s.doc).label()
        };
        let ink = if hidden { p.text_dim } else { p.text };
        let count = members.len();
        let mass: f32 = members.iter().map(|&i| s.mesh.parts[i].mass_g).sum();
        let verb = if hidden { "Show" } else { "Hide" };

        let full = part_row_name(s, &members);
        // A narrow sidebar leaves out which subassembly a part came with; the tooltip has it.
        let shown = match full.rsplit_once('.') {
            Some((_, leaf)) if frame.compact => leaf.to_string(),
            _ => full.clone(),
        };
        let mut name = row().grow(1.0).min_w(0.0).gap(6.0).items_baseline().child(
            text(shown)
                .font(BODY)
                .color(ink)
                .truncate_middle()
                .shrink(),
        );
        let board = is_board_row(s, &members);
        if count > 1 {
            // `×` promises copies of one thing; a board carries different ones.
            let tally = if board {
                format!("{count} parts")
            } else {
                format!("×{count}")
            };
            name = name.child(text(tally).font(META_NUM).color(p.text_dim));
        }
        sec = sec.child(
            list_row(format!("part_row_{}", members[0]), false, p)
                .h(row_h)
                .help(if board {
                    format!("{verb} the board and everything on it")
                } else if count > 1 {
                    format!("{verb} all {count}: {}", first.label)
                } else {
                    format!("{verb} {full}")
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

/// How a part comes to exist, in the word the lists use for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Process {
    Cnc,
    Sheet,
    Print,
    Pcb,
    Wire,
    Tpms,
    Std,
    Buy,
}

impl Process {
    fn of_part(part: &PartInstance) -> Self {
        let lower_name = part.name.to_ascii_lowercase();
        if lower_name.starts_with("wire_") {
            return Self::Wire;
        }
        if lower_name.contains("tpms") || lower_name.contains("gyroid") || lower_name.contains("lattice") {
            return Self::Tpms;
        }
        match &part.kind {
            PartKind::Bought { sku } => {
                if sku.starts_with("WIRE-AWG") {
                    Self::Wire
                } else {
                    Self::Buy
                }
            }
            PartKind::Printed => Self::of_made(&part.material, &[&part.name, &part.label]),
        }
    }

    fn of_part_in_doc(part: &PartInstance, doc: &PartDoc) -> Self {
        let lower_name = part.name.to_ascii_lowercase();
        if lower_name.starts_with("wire_")
            || matches!(&part.kind, PartKind::Bought { sku } if sku.starts_with("WIRE-AWG"))
        {
            return Self::Wire;
        }
        if doc
            .lattices
            .iter()
            .any(|l| part.name == l.target || part.name.starts_with(&format!("{}.", l.target)))
            || lower_name.contains("tpms")
        {
            return Self::Tpms;
        }
        if doc
            .boards
            .iter()
            .any(|b| part.name == b.alias || part.name.starts_with(&format!("{}_", b.alias)))
            || part.material.eq_ignore_ascii_case("FR4")
        {
            return Self::Pcb;
        }
        if doc.uses.iter().any(|u| {
            matches!(u.target, UseTarget::Std(_) | UseTarget::PackItem(_))
                && (part.name == u.alias || part.name.starts_with(&format!("{}.", u.alias)))
        }) {
            return Self::Std;
        }
        Self::of_part(part)
    }

    /// The engine calls everything it does not buy "printed"; the material says how it is made.
    fn of_made(material: &str, names: &[&str]) -> Self {
        const METALS: [&str; 8] = [
            "aluminum",
            "aluminium",
            "steel",
            "brass",
            "copper",
            "titanium",
            "6061",
            "7075",
        ];
        // Metal-filled filaments are still printed.
        const POLYMERS: [&str; 9] = [
            "pla", "petg", "abs", "asa", "tpu", "nylon", "pa12", "pa6", "pc",
        ];
        let words = |raw: &str| -> Vec<String> {
            raw.split(|c: char| !c.is_alphanumeric())
                .map(str::to_lowercase)
                .collect()
        };
        let made_of = words(material);
        let named: Vec<String> = names.iter().flat_map(|name| words(name)).collect();
        let any = |set: &[&str]| made_of.iter().any(|w| set.contains(&w.as_str()));
        let says = |word: &str| made_of.iter().chain(&named).any(|w| w == word);
        if any(&["fr4", "pcb", "pcba"]) || material.to_lowercase().contains("fr-4") {
            Self::Pcb
        } else if any(&POLYMERS) {
            Self::Print
        } else if any(&["5052"]) || (any(&METALS) && says("sheet")) {
            Self::Sheet
        } else if any(&METALS) || says("cnc") {
            Self::Cnc
        } else {
            Self::Print
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Cnc => "CNC",
            Self::Sheet => "Sheet",
            Self::Print => "Print",
            Self::Pcb => "PCB",
            Self::Wire => "Wire",
            Self::Tpms => "TPMS",
            Self::Std => "Std",
            Self::Buy => "Buy",
        }
    }
}

/// Part indices, one entry per sidebar row: identical bought hardware shares a row, because four
/// of the same screw are one line on the bill of materials and one decision in the viewport. The
/// copies a pattern makes (`fin_0` to `fin_11`) share one for the same reason, and a circuit board
/// arrives with its components on it.
fn part_rows(s: &AppState) -> Vec<Vec<usize>> {
    let mut rows: Vec<Vec<usize>> = Vec::new();
    let mut by_sku: HashMap<&str, usize> = HashMap::new();
    // Copies come from one `part` block, so they agree on process, material and colour. Parts that
    // merely number alike do not, and keep their own rows.
    let mut by_stem: HashMap<(&str, &'static str, &str, [u32; 3]), usize> = HashMap::new();
    let mut by_board: HashMap<&str, usize> = HashMap::new();
    for (idx, part) in s.mesh.parts.iter().enumerate() {
        let shared = match &part.kind {
            PartKind::Bought { .. } if board_of(s, part).is_some() => {
                board_of(s, part).map(|board| by_board.entry(board).or_insert(rows.len()))
            }
            PartKind::Bought { sku } => Some(by_sku.entry(sku.as_str()).or_insert(rows.len())),
            PartKind::Printed => pattern_stem(&part.name).map(|stem| {
                let process = Process::of_part_in_doc(part, &s.doc).label();
                let color = part.color.map(f32::to_bits);
                by_stem
                    .entry((stem, process, part.material.as_str(), color))
                    .or_insert(rows.len())
            }),
        };
        match shared {
            Some(&mut at) if at < rows.len() => rows[at].push(idx),
            _ => rows.push(vec![idx]),
        }
    }
    rows
}

/// The `board` a bought part belongs to: the bare board itself, or a component soldered to it.
fn board_of<'a>(s: &'a AppState, part: &PartInstance) -> Option<&'a str> {
    let mut boards = s.doc.boards.iter().map(|b| b.alias.as_str());
    boards.find(|alias| {
        part.name
            .strip_prefix(alias)
            .is_some_and(|rest| rest.is_empty() || rest.starts_with('_'))
    })
}

fn is_board_row(s: &AppState, members: &[usize]) -> bool {
    let first = &s.mesh.parts[members[0]];
    members.len() > 1
        && matches!(first.kind, PartKind::Bought { .. })
        && board_of(s, first).is_some()
}

/// The name a pattern numbered its copies from: `fin` for `fin_3`, `spacer` for `spacer_0_1`.
fn pattern_stem(name: &str) -> Option<&str> {
    let cut = |name| match str::rsplit_once(name, '_') {
        Some((stem, copy))
            if !stem.is_empty()
                && !copy.is_empty()
                && copy.bytes().all(|b| b.is_ascii_digit()) =>
        {
            Some(stem)
        }
        _ => None,
    };
    let stem = cut(name)?;
    Some(cut(stem).unwrap_or(stem))
}

/// A lone part keeps its own name; a group takes the one its source line declares.
fn part_row_name(s: &AppState, members: &[usize]) -> String {
    let first = &s.mesh.parts[members[0]];
    if members.len() == 1 {
        // The engine files wires under `wire_`; the row already says `Wire` beside the name.
        return match first.name.strip_prefix("wire_") {
            Some(net) if Process::of_part(first) == Process::Wire => net.to_string(),
            _ => first.name.clone(),
        };
    }
    if let Some(board) = board_of(s, first).filter(|_| is_board_row(s, members)) {
        return board.to_string();
    }
    let PartKind::Bought { sku } = &first.kind else {
        return pattern_stem(&first.name).unwrap_or(&first.name).to_string();
    };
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

    // Room for label + value inside one row, after paddings, glyph and gaps. Values are chosen to
    // fit it; one that still doesn't takes the next line, and never meets the label.
    let budget = frame.sidebar - 16.0 - 16.0 - 13.0 - 8.0 - 8.0;
    let beside = |value: El| value.align(Align::End).wrap().min_w(0.0).shrink();
    for (idx, chk) in s.proof.checks.iter().enumerate() {
        let passed = chk.severity == Severity::Pass;
        let label = check_label(chk, &s.proof.checks);
        let label_w = label.chars().count() as f32 * LABEL.size * SANS_ADVANCE;
        let value = if passed {
            fit_measure(&chk.measured, MONO_SMALL.size, budget - label_w)
        } else {
            failing_measure(chk, MONO_SMALL.size, budget - label_w)
        };
        let has_figure = value.contains(|c: char| c.is_ascii_digit());
        let value = if has_figure {
            value
        } else {
            capitalised(&value)
        };
        let face = chk.face.clone();

        let mut lines = col().grow(1.0).min_w(0.0).gap(1.0).child(
            row()
                .w_full()
                .flex_wrap()
                .gaps(1.0, 8.0)
                .items_baseline()
                .justify_between()
                .child(
                    text(label)
                        .font(if passed { BODY } else { LABEL })
                        .color(if passed { p.text_muted } else { p.text }),
                )
                .child(
                    beside(text(value))
                        .font(if has_figure { MONO_SMALL } else { META })
                        .color(if passed { p.text_muted } else { p.text }),
                ),
        );
        if !passed {
            // Only a result that needs attention spends a second line, and shows its code.
            lines = lines.child(
                row()
                    .w_full()
                    .flex_wrap()
                    .gaps(1.0, 8.0)
                    .items_baseline()
                    .justify_between()
                    .child(
                        text(chk.code.as_str())
                            .font(MONO_SMALL)
                            .color(severity_color(chk.severity, p)),
                    )
                    .child(beside(limit_cell(&chk.limit, p)).color(p.text_dim)),
            );
        }

        sec = sec.child(
            list_row(format!("check_row_{idx}"), false, p)
                .py(if passed { 2.5 } else { 3.5 })
                .items_start()
                .help(chk.title.clone())
                .on_press(move |st: &mut AppState| match &face {
                    Some(face) => {
                        st.select_face_by_path(face);
                        if matches!(st.tab, Tab::Code | Tab::BuildIt) {
                            st.tab = Tab::View;
                        }
                    }
                    None => st.set_tab(Tab::TryIt),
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

/// The last thing that happened, unless a readout over the model is saying it already.
fn footer_toast(s: &AppState) -> Option<&str> {
    let toast = s.status_toast.as_deref()?;
    let told = s.tab == Tab::TryIt
        && (field_readout(s).is_some_and(|readout| readout.figures == toast)
            || s.solve_summary().is_some_and(|summary| summary == toast));
    (!told).then_some(toast)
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
                .child(
                    tool_stack()
                        .child(tool_dock(s, p))
                        .children(cam_stock_pill(s, p))
                        .children(caliper_pill(s, p, frame.content_w() - 28.0)),
                )
                .child(camera_dock(p)),
        )
        .child(params_rail(s, p, frame))
}

/// The floating controls in the top left corner, one under the other, so none can cover the next
/// however long its words get.
fn tool_stack() -> El {
    col()
        .key("viewport_tool_stack")
        .pin(Some(14.0), Some(14.0), None, None)
        .gap(8.0)
        .items_start()
        .hover_passes_below()
        .wheel_passes_below()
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
        (
            "mode_fea",
            "FEA",
            RenderMode::FeaStress,
            "3D von Mises stress heatmap (F)",
        ),
        (
            "mode_thermal",
            "Thermal",
            RenderMode::Thermal,
            "3D CHT temperature heatmap",
        ),
        (
            "mode_flow",
            "Flow",
            RenderMode::FlowVelocity,
            "3D LBM airflow velocity field",
        ),
        (
            "mode_modal",
            "Modal",
            RenderMode::ModalMode,
            "Fundamental Lanczos vibration mode",
        ),
        (
            "mode_topo",
            "Topo",
            RenderMode::TopoDensity,
            "SIMP topology optimization load-path density",
        ),
    ];

    let mut dock = hud(p).key("viewport_toolbar");
    for (key, label, target, help) in modes {
        let active = mode == target;
        dock = dock.child(
            hud_button(key, active, p)
                .px(8.0)
                .help(help)
                .on_press(move |st: &mut AppState| st.set_render_mode(target))
                .child(text(label).font(META_STRONG).color(if active {
                    p.text
                } else {
                    p.text_muted
                })),
        );
    }
    if s.has_cam_or_cnc() || mode == RenderMode::CamStock {
        let active = mode == RenderMode::CamStock;
        dock = dock.child(
            hud_button("mode_cam", active, p)
                .px(8.0)
                .help("3D CNC dexel stock removal & colored toolpaths")
                .on_press(|st: &mut AppState| st.set_render_mode(RenderMode::CamStock))
                .child(text("CAM").font(META_STRONG).color(if active {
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
    .child(hud_toggle(
        "toggle_caliper",
        Glyph::Caliper,
        "3D digital caliper (M)",
        s.caliper_mode || s.caliper_measurement.is_some(),
        None,
        p,
        AppState::toggle_caliper_mode,
    ))
}

/// Compact floating CAM simulation progress scrubber + post readout while `RenderMode::CamStock`
/// is active in the View tab.
fn cam_stock_pill(s: &AppState, p: &Palette) -> Option<El> {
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
        .child(text(summary).font(META_STRONG.features("'tnum' 1")).color(p.text))
        .child(el().w(1.0).h(14.0).fill(p.border_strong))
        .child(text("Stock sim").font(META).color(p.text_muted))
        .child(
            row().w(116.0).child(slider(
                "cam_sim_scrubber".to_string(),
                SliderLook {
                    frac: s.cam_sim_progress,
                    origin: None,
                    fill: p.accent,
                },
                p,
                AppState::set_cam_sim_progress,
            )),
        )
        .child(
            text(format!("{pct}%"))
                .w(32.0)
                .align(Align::End)
                .font(MONO_SMALL)
                .color(p.text),
        );
    Some(floating_solid(pill, p))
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

    // Pins mark faces of the finished part. The stock simulation shows a billet in its place, and
    // they would hang in the air above it.
    if s.render_mode() != RenderMode::CamStock {
        for marker in pin_markers(s, p) {
            stage = stage.child(marker);
        }
    }
    // While measuring, a click picks an end of the measurement and the pill has the answer.
    if let Some(face) = selected_face(s).filter(|_| !s.caliper_mode) {
        stage = stage.child(face_sheet(s, face, p, frame));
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
    // Orange stock and bright toolpaths fill the stage right behind this key.
    let busy = mode == RenderMode::CamStock;
    let mut keys = row().gap(14.0).items_center();
    for (label, color) in entries {
        keys = keys.child(
            row()
                .gap(6.0)
                .items_center()
                .child(
                    el().size(8.0, 8.0)
                        .radius(p.rounded(0.35))
                        .fill(*color)
                        // The lowest step of a scale can be as dark as the panel under it.
                        .border(1.0, p.text.alpha(0.22)),
                )
                .child(
                    text(*label)
                        .font(META_STRONG)
                        .color(if busy { p.text } else { p.text_muted }),
                ),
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
            .pin(Some(gizmo), None, Some(margin), Some(14.0))
            .justify_center()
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

/// A measurement as the engine words it, taken apart: the figure, what it is, and what else was
/// measured along the way. `Center pitch: 54.000 mm · Ø4.50 / Ø4.50 mm` leads with `54.000 mm`.
fn caliper_figures(summary: &str) -> (&str, &str, String) {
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
fn caliper_pill(s: &AppState, p: &Palette, room: f32) -> Option<El> {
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
            .child(el().w(1.0).h(14.0).fill(p.border_strong))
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

fn face_sheet(s: &AppState, face: &FaceMeta, p: &Palette, frame: Frame) -> El {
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
        // Beside the toolbar where both fit, under it elsewhere.
        .pin(
            None,
            Some(if frame.content_w() < 860.0 {
                56.0
            } else {
                14.0
            }),
            Some(14.0),
            None,
        )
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

/// How the parameters are laid out for one width.
#[derive(Debug, Clone, Copy, PartialEq)]
struct RailPlan {
    per_row: usize,
    cell_w: f32,
    gap: f32,
    rows: usize,
    /// `Keep` and `Reset` take the last slot of the grid instead of a column of their own.
    actions_in_grid: bool,
}

impl RailPlan {
    const ROWS: usize = 2;
    const PAD: f32 = 20.0;
    const ACTIONS_W: f32 = 132.0;
    const ACTIONS_GAP: f32 = 26.0;

    /// At most two rows are ever on screen, so the model keeps its height. A long list first
    /// tightens up, then scrolls.
    fn new(count: usize, content_w: f32) -> Self {
        let whole = content_w - Self::PAD * 2.0;
        let beside = whole - Self::ACTIONS_GAP - Self::ACTIONS_W;
        let fit = |room: f32, least: f32, gap: f32, slots: usize, actions_in_grid: bool| {
            let per_row = (((room + gap) / (least + gap)).floor() as usize).clamp(1, slots.max(1));
            Self {
                per_row,
                cell_w: (room - gap * (per_row - 1) as f32) / per_row as f32,
                gap,
                rows: slots.div_ceil(per_row).max(1),
                actions_in_grid,
            }
        };
        let roomy = fit(beside, 128.0, 26.0, count, false);
        if roomy.rows <= Self::ROWS {
            return roomy;
        }
        let shared = fit(whole, 146.0, 20.0, count + 1, true);
        if shared.rows <= Self::ROWS {
            return shared;
        }
        fit(beside, 146.0, 20.0, count, false)
    }

    fn scrolls(self) -> bool {
        self.rows > Self::ROWS
    }
}

fn params_rail(s: &AppState, p: &Palette, frame: Frame) -> El {
    const CELL_H: f32 = 38.0;
    const ROW_GAP: f32 = 10.0;
    /// How much of a third row shows, so a list that scrolls looks like one.
    const PEEK: f32 = 14.0;

    let params = &s.doc.params;
    let plan = RailPlan::new(params.len(), frame.content_w());

    let mut cells = col()
        .key("param_cells")
        .grow(1.0)
        .w(0.0)
        .min_w(0.0)
        .gap(ROW_GAP);
    if params.is_empty() {
        cells = cells.child(
            text("This file declares no bounded parameters.")
                .font(BODY)
                .color(p.text_dim),
        );
    }
    let slots = params.len() + usize::from(plan.actions_in_grid);
    let last = plan.rows * plan.per_row - 1;
    for start in (0..slots).step_by(plan.per_row) {
        let mut line = row().w_full().h(CELL_H).gap(plan.gap);
        for idx in start..start + plan.per_row {
            line = line.child(if idx < params.len() {
                param_cell(s, idx, plan.cell_w, p)
            } else if plan.actions_in_grid && idx == last {
                row()
                    .w(0.0)
                    .grow(1.0)
                    .h_full()
                    .items_center()
                    .child(el().grow(1.0))
                    .child(param_actions(s, p))
            } else {
                el().w(0.0).grow(1.0)
            });
        }
        cells = cells.child(line);
    }
    let shown = plan.rows.min(RailPlan::ROWS);
    let mut cells_h = shown as f32 * CELL_H + (shown - 1) as f32 * ROW_GAP;
    let mut below = 12.0;
    if plan.scrolls() {
        cells_h += ROW_GAP + PEEK;
        below = 0.0;
        cells = cells
            .h(cells_h)
            .pb(12.0)
            .scroll(ScrollSpec::default())
            .scroll_edge_fade(PEEK);
    }

    let mut rail = row()
        .key("params_dock")
        .w_full()
        .h(12.0 + cells_h + below)
        .px(RailPlan::PAD)
        .pt(12.0)
        .pb(below)
        .gap(RailPlan::ACTIONS_GAP)
        .items_center()
        .fill(p.sidebar)
        .child(cells);
    if !plan.actions_in_grid {
        rail = rail.child(param_actions(s, p));
    }
    rail
}

fn param_cell(s: &AppState, idx: usize, cell_w: f32, p: &Palette) -> El {
    const PAD: f32 = 3.0;
    const GAP: f32 = 8.0;

    let spec = &s.doc.params[idx];
    let val = s.param_value(&spec.name);
    let modified = s.is_param_modified(&spec.name);
    let (min_v, max_v) = (spec.min, spec.max);
    let span = (max_v - min_v).max(1e-4);
    let decimals = step_decimals(spec.step);
    let (dec, inc, drag) = (spec.name.clone(), spec.name.clone(), spec.name.clone());

    let value = format!("{val:.decimals$} {}", spec.unit);
    let value_w = value.chars().count() as f32 * MONO.size * MONO_ADVANCE;
    let label = fit_label(&spec.label, META.size, cell_w - PAD * 2.0 - GAP - value_w);

    col()
        .key(format!("param_card_{idx}"))
        .grow(1.0)
        .w(0.0)
        .min_w(0.0)
        .gap(4.0)
        .help(format!(
            "{} ({}): {min_v:.decimals$} to {max_v:.decimals$} {}",
            spec.label, spec.name, spec.unit
        ))
        .child(
            row()
                .w_full()
                .px(PAD)
                .items_baseline()
                .justify_between()
                .gap(GAP)
                .child(
                    text(label)
                        .font(META)
                        .color(if modified { p.text } else { p.text_muted })
                        .truncate()
                        .min_w(0.0)
                        .shrink(),
                )
                .child(text(value).font(MONO).color(p.text)),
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

/// Decimals that show every step of a parameter exactly: a 0.25 step never reads as 0.3.
fn step_decimals(step: f32) -> usize {
    let whole = |v: f32| (v - v.round()).abs() < 1e-3;
    if whole(step) {
        0
    } else if whole(step * 10.0) {
        1
    } else {
        2
    }
}

/// A label that fits `budget` points. Its last words name the thing and the first ones qualify
/// it, so qualifiers go first: `5052-H32 sheet thickness` → `Sheet thickness`.
fn fit_label(label: &str, size: f32, budget: f32) -> String {
    if sans_width(label, size) <= budget {
        return label.to_string();
    }
    let words: Vec<&str> = label.split_whitespace().collect();
    // Two words stay: `Ø` or `radius` alone names nothing.
    (1..words.len().saturating_sub(1))
        .map(|skip| capitalised(&words[skip..].join(" ")))
        .find(|short| sans_width(short, size) <= budget)
        .unwrap_or_else(|| label.to_string())
}

/// Width of a short run of UI text, before layout. Closer than [`SANS_ADVANCE`] for single words.
fn sans_width(shown: &str, size: f32) -> f32 {
    let advance = |c: char| match c {
        'i' | 'j' | 'l' | 'I' | '.' | ',' | ':' | '\'' | ' ' => 0.29,
        'f' | 'r' | 't' | '(' | ')' | '/' | '-' => 0.40,
        'm' | 'w' | 'M' | 'W' => 0.90,
        c if c.is_uppercase() => 0.72,
        c if c.is_ascii_digit() => 0.65,
        _ => 0.58,
    };
    shown.chars().map(advance).sum::<f32>() * size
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

/// What a summary calls a face. Cuts and facets number the pieces of one face (`housing`,
/// `housing[1]` … `housing[774]`), which tells a reader nothing, so a piece goes by the name of
/// the whole. An index that tells equals apart (`boss[0]` of four, with no plain `boss`) stays.
fn face_title<'a>(path: &'a str, s: &AppState) -> &'a str {
    let Some((whole, index)) = path
        .strip_suffix(']')
        .and_then(|open| open.rsplit_once('['))
    else {
        return path;
    };
    let numbered = !index.is_empty() && index.bytes().all(|b| b.is_ascii_digit());
    // `vent[2][0]` is a side of `vent[2]`.
    if numbered && (whole.ends_with(']') || s.mesh.face_by_path(whole).is_some()) {
        whole
    } else {
        path
    }
}

struct MustResult {
    /// `None` when no check covers the rule: unknown never reads as a pass.
    severity: Option<Severity>,
    evidence: String,
}

/// Finds the proof result that answers one `must` line, with the number behind it.
fn must_result(line: &str, s: &AppState) -> MustResult {
    if PhysicsRule::covers(line) {
        let answer = PhysicsRule::parse(line).and_then(|rule| s.judge_rule(&rule));
        return match answer {
            Some((severity, evidence)) => MustResult {
                severity: Some(severity),
                evidence,
            },
            None => MustResult {
                severity: None,
                evidence: "no solver covers this rule".to_string(),
            },
        };
    }

    let lower = line.to_ascii_lowercase();
    let checks = &s.proof.checks;

    if ["hold", "safety_factor", "stress"]
        .iter()
        .any(|w| lower.contains(w))
    {
        let trimmed = line.trim();
        let matched = s
            .declared_hold_verdicts
            .iter()
            .find(|(raw, _)| raw.trim() == trimmed)
            .or_else(|| {
                parts_proof::parse_must_hold_rule(trimmed).and_then(|spec| {
                    s.declared_hold_verdicts
                        .iter()
                        .find(|(_, v)| (v.force_n - spec.force_n).abs() < 0.05)
                })
            });
        if let Some((_, verdict)) = matched {
            let severity = if verdict.passed {
                Severity::Pass
            } else if verdict.warn {
                Severity::Warn
            } else {
                Severity::Fail
            };
            let evidence = if (verdict.sf_xy - verdict.sf_z).abs() < 0.05 {
                format!("{:.1}× at {:.0} N", verdict.min_sf, verdict.force_n)
            } else {
                format!("{:.1}× in Z at {:.0} N", verdict.min_sf, verdict.force_n)
            };
            return MustResult {
                severity: Some(severity),
                evidence,
            };
        }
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
    let first = bytes.len() - line.trim_start().len();
    let mut i = 0;
    // Set by a number and kept across the space after it, where its unit stands.
    let mut counted = false;

    while i < bytes.len() {
        let b = bytes[i];
        let after_number = counted;
        counted &= b == b' ';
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
            counted = i == unit;
            continue;
        }
        if b.is_ascii_alphabetic() || b == b'_' {
            let start = i;
            while i < bytes.len() && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                i += 1;
            }
            if after_number && line[start..].starts_with("N*m") {
                i = start + "N*m".len();
            }
            let word = &line[start..i];
            // `heat`, `fan`, `magnet` and `motor` open a declaration; anywhere else on a line
            // they are the names of parts and faces. The new units only follow a number.
            let declares = start == first && matches!(word, "heat" | "fan" | "magnet" | "motor");
            let measures =
                after_number && matches!(word, "W" | "cfm" | "Hz" | "C" | "N*m" | "m" | "fins");
            if declares
                || matches!(
                    word,
                    "parts" | "param" | "buy" | "must" | "part" | "profile"
                )
            {
                spans.push(Span::new(start, i).color(keyword));
            } else if measures
                || matches!(
                    word,
                    "in" | "step" | "x" | "mm" | "deg" | "N" | "MPa" | "g" | "eur" | "EUR"
                )
            {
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
    let stage_w = frame.content_w() - frame.bench_w() - 28.0;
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
                    el().key("try_vp_pane").grow(1.0).min_w(0.0).h_full().child(
                        viewport_stage(s, p, frame, false).child(
                            tool_stack()
                                .child(try_actions_dock(s, p))
                                .children(solve_pareto_card(s, p))
                                .children(field_readout(s).map(|r| readout_pill(s, r, stage_w, p)))
                                .children(caliper_pill(s, p, stage_w)),
                        ),
                    ),
                )
                .child(test_bench(s, p, frame).w(frame.bench_w())),
        )
        .child(proof_audit(s, p, frame))
}

/// Compact viewport action dock in Try It for Autonomous Parametric Solve, SIMP topology
/// optimization, toolpath-exact FEA, and live joint playback.
fn try_actions_dock(s: &AppState, p: &Palette) -> El {
    let solve_active = s.solve_report.is_some();
    let topo_active = s.render_mode() == RenderMode::TopoDensity;
    let tp_active = s.shows_toolpath_fea();
    let mut dock = hud(p)
        .key("try_actions_dock")
        .child(
            hud_button("btn_try_solve", solve_active, p)
                .px(8.0)
                .help(if solve_active {
                    "Hide the Autonomous Solve & Pareto panel"
                } else {
                    "Optimize bounded parameters against every proof rule and plot the Pareto front"
                })
                .on_press(|st: &mut AppState| {
                    if st.solve_report.is_some() {
                        st.solve_report = None;
                    } else {
                        st.run_autonomous_solve();
                    }
                })
                .child(text("Solve").font(META_STRONG).color(if solve_active {
                    p.text
                } else {
                    p.text_muted
                })),
        )
        .child(
            hud_button("btn_try_optimize", topo_active, p)
                .px(8.0)
                .help(if topo_active {
                    "Back to the material view"
                } else {
                    "Find the load paths worth printing dense, without new overhangs"
                })
                .on_press(|st: &mut AppState| {
                    let lit = st.render_mode() == RenderMode::TopoDensity;
                    st.set_render_mode(if lit {
                        RenderMode::Shaded
                    } else {
                        RenderMode::TopoDensity
                    });
                })
                .child(text("Optimize").font(META_STRONG).color(if topo_active {
                    p.text
                } else {
                    p.text_muted
                })),
        )
        .child(
            hud_button("btn_try_toolpath_fea", tp_active, p)
                .px(8.0)
                .help(if tp_active {
                    "Back to the material view"
                } else {
                    "Slice the part and solve stress along its real roads and seams"
                })
                .on_press(|st: &mut AppState| {
                    if st.shows_toolpath_fea() {
                        st.set_render_mode(RenderMode::Shaded);
                    } else {
                        st.run_toolpath_fea();
                    }
                })
                .child(text("Toolpath FEA").font(META_STRONG).color(if tp_active {
                    p.text
                } else {
                    p.text_muted
                })),
        );
    if s.has_articulated_joint() {
        let playing = s.joint_playing;
        let ink = if playing { p.text } else { p.text_muted };
        dock = dock
            .child(el().w(1.0).h(14.0).mx(3.0).fill(p.border_strong))
            .child(
                hud_button("btn_joint_play", playing, p)
                    .px(8.0)
                    .gap(5.0)
                    .help(if playing {
                        "Hold the joint where it is"
                    } else {
                        "Swing the joint through its range"
                    })
                    .on_press(AppState::toggle_joint_playback)
                    .child(glyph(
                        if playing { Glyph::Pause } else { Glyph::Play },
                        11.0,
                        ink,
                    ))
                    .child(
                        text(if playing { "Pause" } else { "Play" })
                            .font(META_STRONG)
                            .color(ink),
                    ),
            );
    }
    dock
}

/// What the solver found, under the button that started it. Narrow and low, because the model it
/// is about stands right behind it.
fn solve_pareto_card(s: &AppState, p: &Palette) -> Option<El> {
    const W: f32 = 265.0;
    const PAD: f32 = 11.0;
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
        if rep.converged { "Converged" } else { "Best effort" },
        signed_percent(rep.mass_delta_pct)
    );

    let header = row()
        .w_full()
        .gap(6.0)
        .items_center()
        .child(severity_glyph(sev, 12.0, p))
        .child(text("Autonomous Solve").font(LABEL).color(p.text).grow(1.0))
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
            soft_button("btn_solve_keep_best", p)
                .h(24.0)
                .px(11.0)
                .fill(p.accent)
                .hover_brightness(1.08)
                .help("Write the winning parameter values into the .parts file")
                .on_press(AppState::keep_best_solve)
                .child(text("Keep best").font(META_STRONG).color(p.on_accent)),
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
                .help(if moved { "Changed by the solver" } else { "Unchanged" })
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
struct FieldReadout {
    key: &'static str,
    severity: Severity,
    figures: String,
    help: String,
    /// The result can be handed to the slicer.
    applies: bool,
}

fn field_readout(s: &AppState) -> Option<FieldReadout> {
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
fn readout_pill(s: &AppState, readout: FieldReadout, room: f32, p: &Palette) -> El {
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

/// The one word on the bench, judged on the same numbers the bench shows: the solved stress field
/// when there is one, the beam estimate until then.
fn bench_verdict(s: &AppState, target: f32) -> (&'static str, Severity) {
    let (holds, margin) = match &s.fea_result {
        Some(fea) => (fea.passed, fea.safety_factor_xy.min(fea.safety_factor_z)),
        None => (
            s.sim.passed,
            s.sim.safety_factor_xy.min(s.sim.safety_factor_z),
        ),
    };
    // The worst answer among the physics rules the file declares.
    let physics = s
        .physics_rules()
        .iter()
        .filter_map(|rule| s.judge_rule(rule))
        .map(|(severity, _)| severity)
        .max_by_key(|severity| match severity {
            Severity::Pass => 0,
            Severity::Warn => 1,
            Severity::Fail => 2,
        });
    if s.sim.swept_collision {
        ("Collision", Severity::Fail)
    } else if !holds {
        ("Overloaded", Severity::Fail)
    } else if s.try_it_suite.as_ref().is_some_and(|suite| !suite.passed) {
        ("Motion fails", Severity::Fail)
    } else if physics == Some(Severity::Fail) {
        ("Misses a rule", Severity::Fail)
    } else if margin < target {
        ("Below target", Severity::Warn)
    } else if physics == Some(Severity::Warn) {
        ("Near a limit", Severity::Warn)
    } else {
        ("Within limits", Severity::Pass)
    }
}

fn test_bench(s: &AppState, p: &Palette, frame: Frame) -> El {
    let target = s.sim_target();
    let (status, severity) = bench_verdict(s, target);

    let articulated = s.has_articulated_joint();
    let mut inputs = row().w_full().gap(24.0).child(bench_input(
        "load",
        BenchInput {
            label: "Load",
            value: s.sim_inputs.load_n,
            unit: "N",
            range: [10.0, s.max_load_n()],
            step: 5.0,
            inline: frame.short() && !articulated,
        },
        p,
        AppState::set_load_n,
    ));
    if articulated {
        let swing_label = if s.doc.model_kind == ModelKind::GearedLatch {
            "Cam angle"
        } else if s.doc.model_kind == ModelKind::CableClip {
            "Latch swing"
        } else {
            "Joint travel"
        };
        let (j_min, j_max) = match s.doc.model_kind {
            ModelKind::CableClip | ModelKind::GearedLatch => (0.0, 95.0),
            _ => s.joint_range_deg(),
        };
        inputs = inputs.child(bench_input(
            "swing",
            BenchInput {
                label: swing_label,
                value: s.sim_inputs.latch_angle_deg,
                unit: "°",
                range: [j_min, j_max],
                step: 5.0,
                inline: false,
            },
            p,
            AppState::set_latch_angle,
        ));
    }

    let (peak_stress_mpa, deflection_mm, sf_xy, sf_z, critical, source) = match &s.fea_result {
        Some(fea) => (
            fea.peak_von_mises_mpa,
            fea.max_deflection_mm,
            fea.safety_factor_xy,
            fea.safety_factor_z,
            fea.critical_face.clone(),
            format!("H8 FEA · {} elems", fea.element_count),
        ),
        None => (
            s.sim.peak_stress_mpa,
            s.sim.deflection_mm,
            s.sim.safety_factor_xy,
            s.sim.safety_factor_z,
            s.sim.critical_face.clone(),
            "Estimated".to_string(),
        ),
    };
    let mat_props = s
        .fea_material
        .props()
        .effective_at_creep_hours(s.creep_hours);
    let yield_xy_mpa = mat_props.yield_xy_mpa as f32;
    let yield_z_mpa = mat_props.yield_z_mpa as f32;

    let stress_header = row()
        .w_full()
        .items_baseline()
        .justify_between()
        .child(text("Anisotropic stress").font(TITLE).color(p.text))
        .child(text(source).font(META).color(p.text_dim));

    let pill_pad = if frame.compact { 7.0 } else { 8.0 };
    let orient = |key: &'static str, label: &'static str, orient: PrintOrientation| {
        choice(key, label, s.fea_orientation == orient, p, move |st| {
            st.set_fea_orientation(orient)
        })
        .px(pill_pad)
    };
    let aged = s.creep_hours >= 100.0;
    let creep = |key: &'static str, label: &'static str, hours: f32| {
        choice(key, label, aged == (hours >= 100.0), p, move |st| {
            st.set_creep_hours(hours)
        })
        .px(pill_pad)
    };
    // How the part was printed, then how long it has carried the load.
    let fea_controls = row()
        .key("try_fea_controls")
        .w_full()
        .items_center()
        .justify_between()
        .child(
            segmented("fea_orient_toggle", p)
                .help("How the part lies on the plate, which sets its weak direction")
                .child(orient(
                    "fea_orient_upright",
                    "Upright",
                    PrintOrientation::UprightZ,
                ))
                .child(orient(
                    "fea_orient_flat_x",
                    "Flat X",
                    PrintOrientation::FlatOnSideX,
                ))
                .child(orient(
                    "fea_orient_flat_y",
                    "Flat Y",
                    PrintOrientation::FlatOnSideY,
                )),
        )
        .child(
            row()
                .gap(8.0)
                .items_center()
                .help("Strength left after carrying the load this long")
                .child(text("Creep").font(META).color(p.text_dim))
                .child(
                    segmented("fea_creep_toggle", p)
                        .child(creep("fea_creep_0h", "0 h", 0.0))
                        .child(creep("fea_creep_1000h", "1000 h", 1000.0)),
                ),
        );

    let mut critical_tile = quiet(col().key("crit_face_tile"), p)
        .w(0.0)
        .grow(1.0)
        .gap(3.0)
        .child(text("Critical face").font(META).color(p.text_dim))
        // Sits on the baseline of the two figures beside it.
        .child(
            match face_title(&critical, s) {
                "" => text("None").font(META).color(p.text_dim),
                name => face_path(name, p).wrap_anywhere(),
            }
            .w_full()
            .pt(6.0),
        );
    if !critical.is_empty() {
        critical_tile = critical_tile
            .help(format!("Show {critical} in the viewport"))
            .on_press(move |st: &mut AppState| st.select_face_by_path(&critical));
    }
    let stat_w = if frame.compact { 74.0 } else { 88.0 };
    let stats = row()
        .key("try_stats")
        .w_full()
        .gap(12.0)
        .items_start()
        .child(
            stat(
                "Peak stress",
                measure(&format!("{peak_stress_mpa:.1}"), "MPa", STAT, p),
                p,
            )
            .w(stat_w),
        )
        .child(
            stat(
                "Deflection",
                measure(&format!("{deflection_mm:.3}"), "mm", STAT, p),
                p,
            )
            .w(stat_w),
        )
        .child(critical_tile);

    let highest = sf_xy.max(sf_z).max(target);
    let scale = [5.0, 10.0, 20.0, 50.0]
        .into_iter()
        .find(|top| highest <= *top * 0.98)
        .unwrap_or(100.0);
    let gauge = |title: &'static str, axis: &'static str, factor: f32, yield_mpa: f32| {
        // Without the scale under the gauges, each one names the target its mark stands for.
        let note = if frame.short() {
            format!("{axis} min {target:.1}×")
        } else {
            format!("{axis} yield {yield_mpa:.0} MPa")
        };
        safety_gauge(title, axis, note, factor, target, scale, p)
    };
    let scale_row = (!frame.short()).then(|| safety_scale(target, scale, p).mt(-4.0));
    let pad = if frame.short() { 10.0 } else { 12.0 };

    col()
        .key("try_bench_pane")
        .h_full()
        .min_h(0.0)
        .fill(p.sidebar)
        .scroll(ScrollSpec::default())
        .scroll_edge_fade(18.0)
        .px(frame.summary_pad())
        .pt(pad)
        .pb(pad)
        .gap(frame.bench_gap())
        .child(
            row()
                .w_full()
                .items_center()
                .justify_between()
                .child(text("Test bench").font(TITLE).color(p.text))
                .child(
                    row()
                        .key("bench_status")
                        .gap(6.0)
                        .items_center()
                        .child(severity_glyph(severity, 13.0, p))
                        .child(text(status).font(LABEL).color(p.text)),
                ),
        )
        .child(inputs)
        .children(motion_summary(s, articulated, frame, p))
        .child(hairline(p))
        .child(stress_header)
        .child(fea_controls)
        .child(stats)
        .child(
            col()
                .key("safety_gauges")
                .w_full()
                .mt(2.0)
                .gap(7.0)
                .child(gauge("Along layers", "XY", sf_xy, yield_xy_mpa))
                .child(gauge("Across layers", "Z", sf_z, yield_z_mpa))
                .children(scale_row),
        )
        .child(hairline(p))
        .child(physics_section(s, p, frame))
}

/// The solved fields beyond strength: which one colours the model, and the figure each one gives.
fn physics_section(s: &AppState, p: &Palette, frame: Frame) -> El {
    let mode = s.render_mode();
    let pad = if frame.compact { 7.0 } else { 9.0 };
    let field = |key: &'static str, label: &'static str, help: &'static str, field: RenderMode| {
        // Toolpath FEA wears the stress colours too, and lights its own button.
        let active = mode == field && !s.shows_toolpath_fea();
        // Pressing the lit field again gives the material view back.
        choice(key, label, active, p, move |st| {
            let lit = st.render_mode() == field && !st.shows_toolpath_fea();
            st.set_render_mode(if lit { RenderMode::Shaded } else { field });
        })
        .px(pad)
        .help(if active {
            "Back to the material view"
        } else {
            help
        })
    };
    let header = row()
        .w_full()
        .items_center()
        .justify_between()
        .child(
            text(if frame.compact {
                "Physics"
            } else {
                "Multi-physics"
            })
            .font(TITLE)
            .color(p.text),
        )
        .child(
            segmented("try_field_toggle", p)
                .child(field(
                    "btn_try_fea_stress",
                    "Stress",
                    "Colour the model by von Mises stress (F)",
                    RenderMode::FeaStress,
                ))
                .child(field(
                    "try_field_thermal",
                    "Thermal",
                    "Colour the model by temperature",
                    RenderMode::Thermal,
                ))
                .child(field(
                    "try_field_flow",
                    "Flow",
                    "Colour the model by air speed",
                    RenderMode::FlowVelocity,
                ))
                .child(field(
                    "try_field_modal",
                    "Modal",
                    "Colour the model by its first vibration mode",
                    RenderMode::ModalMode,
                )),
        );
    col()
        .key("try_physics")
        .w_full()
        .gap(if frame.short() { 5.0 } else { 7.0 })
        .child(header)
        .children(physics_readouts(s, p, frame))
        .children(top_lever(s, p, frame))
}

/// One solved figure on the bench, with what it depends on under it.
struct PhysicsFigure {
    label: String,
    value: String,
    note: String,
    help: String,
    severity: Severity,
}

/// Only results that stand on something the file declares, or that every solid has.
fn physics_figures(s: &AppState, frame: Frame) -> Vec<PhysicsFigure> {
    // A figure takes the colour of the rule it answers. One without a rule is only a figure.
    let judged = |about: fn(&PhysicsRule) -> bool| {
        s.physics_rules()
            .iter()
            .filter(|rule| about(rule))
            .filter_map(|rule| s.judge_rule(rule))
            .map(|(severity, _)| severity)
            .find(|severity| *severity != Severity::Pass)
            .unwrap_or(Severity::Pass)
    };
    let mut figures = Vec::new();
    if let Some(cht) = s
        .cht_report
        .as_ref()
        .filter(|_| !s.doc.heat_sources.is_empty())
    {
        figures.push(PhysicsFigure {
            label: "Thermal".into(),
            value: format!("{:.1} °C", cht.max_soc_c),
            note: format!("wall {:.0} °C", cht.max_wall_c),
            help: typographic(&cht.summary),
            severity: judged(|r| matches!(r, PhysicsRule::Temperature { .. })),
        });
    }
    if let Some(modal) = &s.modal_report {
        let shaper = modal.klipper_shaper.as_str();
        figures.push(PhysicsFigure {
            label: "Modal f₁".into(),
            value: format!("{:.0} Hz", modal.fundamental_hz),
            note: if frame.compact {
                shaper.to_string()
            } else {
                format!("Klipper {shaper}")
            },
            help: typographic(&modal.summary),
            severity: judged(|r| matches!(r, PhysicsRule::Resonance { .. })),
        });
    }
    if let Some(drop) = &s.drop_report {
        figures.push(PhysicsFigure {
            label: format!("Drop {} m", s.drop_height_m()),
            value: format!("{:.2}×", drop.boss_shear_sf),
            note: format!("{:.0} G", drop.peak_deceleration_g),
            help: typographic(&drop.summary),
            severity: judged(|r| matches!(r, PhysicsRule::Drop { .. })),
        });
    }
    if let Some(mag) = &s.mag_report {
        let gap = s.effective_params().get("magnet_gap").copied();
        figures.push(PhysicsFigure {
            label: "Magnet".into(),
            value: format!("{:.1} N", mag.pull_force_n),
            note: format!("{:.2} mm", gap.unwrap_or(0.40)),
            help: typographic(&mag.summary),
            severity: judged(|r| matches!(r, PhysicsRule::Pull { .. })),
        });
    }
    if let Some(mc) = &s.mc_report {
        figures.push(PhysicsFigure {
            label: "Yield".into(),
            value: format!("{:.1}%", mc.assembly_yield_pct),
            note: format!("Cpk {:.2}", mc.cpk),
            help: typographic(&mc.summary),
            severity: judged(|r| matches!(r, PhysicsRule::Assembly { .. })),
        });
    }
    figures
}

fn physics_readouts(s: &AppState, p: &Palette, frame: Frame) -> Option<El> {
    let figures = physics_figures(s, frame);
    if figures.is_empty() {
        return None;
    }
    // A full strip spreads over the bench; two or three figures stay together at its left edge.
    let mut strip = row().key("try_physics_readouts").w_full().items_start();
    let full = figures.len() > 3;
    strip = if full {
        strip.justify_between()
    } else {
        strip.gap(28.0)
    };
    for figure in figures {
        let ink = match figure.severity {
            Severity::Pass => p.text,
            severity => severity_color(severity, p),
        };
        let label = text(figure.label).font(META).color(p.text_dim);
        let value = text(figure.value).font(MONO).color(ink);
        let note = text(figure.note).font(META_NUM).color(p.text_dim);
        let tile = col()
            .gap(if frame.short() { 1.0 } else { 2.0 })
            .help(figure.help)
            .child(label);
        // Two figures in a short window have the width to keep their notes beside them.
        strip = strip.child(if frame.short() && !full {
            tile.child(row().gap(8.0).items_baseline().child(value).child(note))
        } else {
            tile.child(value).child(note)
        });
    }
    Some(strip)
}

/// The parameter that buys the most margin per gram, and the step that would try it.
fn top_lever(s: &AppState, p: &Palette, frame: Frame) -> Option<El> {
    let report = s.gradients_report.as_ref()?;
    let best = report.best_pareto_param.as_ref()?;
    let lever = report.gradients.iter().find(|g| g.param_name == *best)?;
    let real_minus = |value: String| value.replace('-', "−");
    // Small slopes keep two figures, so a real lever never reads as zero.
    let decimals = if lever.d_sf_dp.abs() < 0.95 { 2 } else { 1 };
    let slope = real_minus(format!("{:+.decimals$}", lever.d_sf_dp));
    let step = real_minus(format!(
        "{:+.*}",
        step_decimals(lever.suggested_delta.abs() as f32),
        lever.suggested_delta
    ));
    let label = "Top lever";
    let figure = format!("{best} {slope} SF/{}", lever.unit);
    let trial = format!("try {step} {}", lever.unit);
    // The step to try is the first thing a long parameter name pushes out.
    let needed = sans_width(label, META.size)
        + figure.chars().count() as f32 * MONO_SMALL.size * MONO_ADVANCE
        + sans_width(&trial, META.size)
        + 24.0;
    let trial = (needed <= frame.bench_w() - 2.0 * frame.summary_pad())
        .then(|| text(trial).font(META_NUM).color(p.text_dim));
    Some(
        row()
            .key("try_top_lever")
            .w_full()
            .gap(8.0)
            .items_baseline()
            .help(typographic(&report.summary))
            .child(text(label).font(META).color(p.text_dim))
            .child(text(figure).font(MONO_SMALL).color(p.text))
            .child(el().grow(1.0))
            .children(trial),
    )
}

/// What moving the parts showed: whether the swing is clear, and what the 120 Hz run measured.
fn motion_summary(s: &AppState, articulated: bool, frame: Frame, p: &Palette) -> Option<El> {
    let collides = s.sim.swept_collision;
    // A clear swing gives its line up where height is scarce; a collision never does.
    let roomy = frame.content_h() >= 700.0;
    let swing = (collides || articulated && roomy).then(|| {
        // The headline fits one line; the swept range behind it stays in the tooltip.
        let note = s.sim.swept_note.replace("..", " to ");
        let headline = note.split(" (").next().unwrap_or(&note).to_string();
        text(if collides { note.clone() } else { headline })
            .help(note)
            .font(NOTE)
            .color(if collides { p.fail } else { p.text_muted })
            .wrap()
    });
    let Some(suite) = &s.try_it_suite else {
        return swing;
    };
    let passed = suite.assertions.iter().filter(|a| a.passed).count();
    let severity = if suite.passed && !collides {
        Severity::Pass
    } else {
        Severity::Fail
    };
    let mut detail = format!(
        "XPBD {passed}/{} pass · tip {:.0}°",
        suite.assertions.len(),
        suite.tipping.critical_tilt_deg
    );
    if let Some(snap) = &suite.snap_fit {
        detail.push_str(&format!(" · snap {:.1}%", snap.max_strain_pct));
    }
    let alone = swing.is_none();
    Some(
        row()
            .key("try_xpbd_summary")
            .w_full()
            .gap(8.0)
            .items_center()
            .child(severity_glyph(severity, 13.0, p))
            .child(
                col().w(0.0).grow(1.0).children(swing).child(
                    text(detail).font(NOTE).wrap().color(if alone {
                        p.text_muted
                    } else {
                        p.text_dim
                    }),
                ),
            )
            .child(
                soft_button("btn_xpbd_step", p)
                    .h(22.0)
                    .px(8.0)
                    .help("Advance 120 Hz XPBD mechanism playback")
                    .on_press(AppState::step_xpbd_frame)
                    .child(text("Step").font(META_STRONG).color(p.text)),
            ),
    )
}

struct BenchInput {
    label: &'static str,
    value: f32,
    unit: &'static str,
    range: [f32; 2],
    step: f32,
    /// Sets the label beside the figure instead of above it, where there is width but no height.
    inline: bool,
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
        inline,
    } = input;
    let label = text(label).font(META).color(p.text_dim);
    let figure = measure(&format!("{value:.0}"), unit, READOUT, p);
    let (above, figure) = if inline {
        let line = row().gap(10.0).items_baseline();
        (None, line.child(label).child(figure))
    } else {
        (Some(label), figure)
    };
    col()
        .key(format!("bench_{key}"))
        .w(0.0)
        .grow(1.0)
        .gap(1.0)
        .children(above)
        .child(
            row()
                .w_full()
                .items_center()
                .justify_between()
                .child(figure)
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
    note: String,
    factor: f32,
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
    // The engine stops counting at 99.9, so that figure is a floor and not a measurement.
    let shown = if factor > 99.85 {
        "≥ 99.9".to_string()
    } else {
        format!("{factor:.1}")
    };
    let (track, tick, gap) = (p.surface_hover, p.text, p.sidebar);
    let rounding = p.rounded(0.5).min(3.0);

    col()
        .key(format!("gauge_{axis}"))
        .w_full()
        .gap(1.0)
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
                        .child(text(note).font(META).color(p.text_dim)),
                )
                .child(measure(&shown, "×", STAT, p)),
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
}

/// The scale both gauges share, with the target named under its mark.
fn safety_scale(target: f32, scale: f32, p: &Palette) -> El {
    row()
        .key("gauge_scale")
        .w_full()
        .child(el().w_frac((target / scale).clamp(0.0, 1.0)))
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
        )
}

fn proof_audit(s: &AppState, p: &Palette, frame: Frame) -> El {
    const LIMIT_W: f32 = 156.0;
    const EVIDENCE_W: f32 = 64.0;
    const CODE_W: f32 = 74.0;
    let wide = !frame.compact;
    // Room for a diameter and its gap side by side; in a narrower table the gap wraps under it.
    let measured_w = match frame.content_w() {
        w if w >= 1000.0 => 244.0,
        _ if wide => 200.0,
        _ => 168.0,
    };
    let row_h = if wide { 30.0 } else { 27.0 };
    // A face path is there to be read and copied, so its column follows the longest one.
    let longest_face = s
        .proof
        .checks
        .iter()
        .filter_map(|c| c.face.as_deref())
        .map(|path| face_title(path, s).chars().count())
        .max()
        .unwrap_or(0);
    let face_w = (longest_face as f32 * MONO_SMALL.size * MONO_ADVANCE + 4.0).clamp(116.0, 176.0);
    // Full titles where the longest one fits; otherwise every row uses its short name, so the
    // column never mixes the two or cuts one off.
    let wide_only = if wide {
        face_w + EVIDENCE_W + 32.0
    } else {
        0.0
    };
    let gaps = 13.0 + 12.0 + 48.0 + 40.0;
    let fixed = wide_only + CODE_W + measured_w + LIMIT_W + gaps;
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
        header = header.child(head("Face").w(face_w));
    }
    header = header
        .child(head("Measured").w(measured_w))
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
        .scroll_edge_fade(22.0)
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
        let named = chk.face.as_deref().map(|path| face_title(path, s));
        // The table names the face; the exact path of a numbered piece stays one hover away.
        let detail = match &chk.face {
            Some(path) if named != Some(path) => {
                format!("{} ({path})", typographic(&chk.detail))
            }
            _ => typographic(&chk.detail),
        };
        let passed = chk.severity == Severity::Pass;
        let mut line =
            list_row(format!("audit_row_{idx}"), false, p)
                .min_h(row_h)
                .py(4.0)
                .gap(16.0)
                .help(detail)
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
                                typographic(&chk.title)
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
            line = line.child(match named {
                Some(name) => face_path(name, p).w(face_w),
                None => text("Whole model").font(META).color(p.text_dim).w(face_w),
            });
        }
        line = line
            .child(measured_cell(chk, p).w(measured_w))
            .child(limit_cell(&chk.limit, p).wrap().w(LIMIT_W));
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
        .max_h(frame.audit_h())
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

/// What a check found. A fit shows the bore and, beside it, the gap its limit is about.
fn measured_cell(chk: &CheckItem, p: &Palette) -> El {
    let reading = Reading::of(&chk.measured);
    let has_figure = reading.figure.contains(|c: char| c.is_ascii_digit());
    let figure = if has_figure {
        // Lines break between facts, never inside a date or between a number and its unit.
        let kept = reading
            .figure
            .replace(' ', "\u{a0}")
            .replace("·\u{a0}", "· ");
        text(kept).font(MONO_SMALL).wrap_anywhere()
    } else {
        text(capitalised(&reading.figure)).font(META).wrap()
    }
    .color(p.text);
    let Some(gap) = reading.gap else {
        return figure;
    };
    let ink = match chk.severity {
        Severity::Pass => p.text_muted,
        severity => severity_color(severity, p),
    };
    row()
        .flex_wrap()
        .items_baseline()
        .gap(1.0)
        .child(figure.pr(9.0))
        .child(text(format!("gap {gap}")).font(MONO_SMALL).color(ink))
}

/// Limits that are quantities line up in mono; limits that are sentences read in sans.
fn limit_cell(limit: &str, p: &Palette) -> El {
    let limit = typographic(limit);
    let letters = limit.chars().filter(|c| c.is_alphabetic()).count();
    let is_quantity = limit.starts_with(['≤', '≥', '+', 'Ø', '−']) && letters <= 12;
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
    let left_w = frame.plate_w();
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
    const LEGEND_H: f32 = 26.0;
    let layer = s.plate_layer();
    let total = layer.total;
    // Header, legend, axis labels and scrubber take their share; the plate keeps the rest, square.
    let size = (width - PAD * 2.0 - AXIS)
        .min(height - 48.0 - LEGEND_H - 24.0 - 68.0 - 12.0)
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
                    text(format!("Layer {} of {total}", layer.index + 1))
                        .font(BODY)
                        .color(p.text_muted),
                ),
        )
        .child(text(layer_figures(s)).font(META).color(p.text_dim));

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
        .children(finished_parts(s, size, p))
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
                frac: (layer.index as f32 + 0.5) / total as f32,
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
            col().grow(1.0).min_h(0.0).w_full().center().child(
                col()
                    .child(if size >= 420.0 {
                        toolpath_legend(s, p, true).w(size).min_h(LEGEND_H).ml(AXIS)
                    } else {
                        // Not enough plate to line up with: borrow the width of the axis.
                        toolpath_legend(s, p, false)
                            .w(size + AXIS)
                            .min_h(LEGEND_H)
                            .pb(4.0)
                    })
                    .child(row().child(y_axis).child(plate))
                    .child(x_axis),
            ),
        )
        .child(scrubber)
}

/// What this layer amounts to: `10 contours, 14 s`.
fn layer_figures(s: &AppState) -> String {
    let assembled = &s.fab.active_layer;
    let Some(tp) = &s.layer_toolpath else {
        let count = assembled.contour_count;
        return format!("{count} {}", plural(count, "contour", "contours"));
    };
    // Every closed contour starts at one seam.
    let count = tp.seams.len();
    let secs = tp.est_seconds.round().max(1.0) as u32;
    let time = if secs < 60 {
        format!("{secs} s")
    } else {
        format!("{} min {} s", secs / 60, secs % 60)
    };
    let mut figures = format!("{count} {}, {time}", plural(count, "contour", "contours"));
    // Overhangs are found on the assembled model, so they only speak for a plate layer at the
    // same height.
    if assembled.overhang_segments > 0 && (assembled.z_mm - tp.z_mm).abs() < 0.01 {
        figures.push_str(", overhanging");
    }
    figures
}

/// Which colour is which, in the order a layer is read: walls, fill, then the marks. A kind this
/// layer does not use keeps its place as an open ring, so nothing jumps while scrubbing.
fn toolpath_legend(s: &AppState, p: &Palette, roomy: bool) -> El {
    let inks = p.toolpath_inks();
    let has = |kind: ToolpathKind| {
        s.layer_toolpath
            .as_ref()
            .is_some_and(|tp| tp.moves.iter().any(|m| m.kind == kind))
    };
    let dot = |ink: Color, on: bool| {
        let dot = el().size(7.0, 7.0).radius(3.5);
        if on {
            dot.fill(ink)
        } else {
            dot.border(1.0, ink)
        }
    };
    let entry = |label: &'static str, mark: El, on: bool| {
        row()
            .key(format!("legend_{label}"))
            .gap(6.0)
            .items_center()
            .child(mark)
            .child(
                text(label)
                    .font(META)
                    .color(if on { p.text_muted } else { p.text_dim }),
            )
            .help(if on {
                format!("{label} on this layer")
            } else {
                format!("{label}: none on this layer")
            })
    };
    let kind = |label: &'static str, ink: Color, kind: ToolpathKind| {
        entry(label, dot(ink, has(kind)), has(kind))
    };

    let seams = s
        .layer_toolpath
        .as_ref()
        .is_some_and(|tp| !tp.seams.is_empty());
    let seam = canvas(seam_dot(Shape::new(), [4.5, 4.5], 4.0, p.accent, p).view_box(9.0, 9.0));
    let zone =
        canvas(exclusion_hatch(Shape::new(), [0.5, 0.5, 8.0, 8.0], 4.0, p).view_box(9.0, 9.0));

    // Closer together when more than one optional kind is on, so the plate below keeps its place.
    let optional = [
        s.gcode_show_travel,
        s.fea_reinforce_enabled,
        s.mouse_ears_enabled,
    ];
    let full = optional.into_iter().filter(|on| *on).count() > 1;
    let mut legend = row()
        .key("toolpath_legend")
        .flex_wrap()
        .items_center()
        .gaps(3.0, if roomy && !full { 14.0 } else { 9.0 })
        .child(kind("Outer", inks.outer, ToolpathKind::OuterPerimeter))
        .child(kind("G2/G3 arc", inks.arc, ToolpathKind::AnalyticBoreArc))
        .child(kind("Inner", inks.inner, ToolpathKind::InnerPerimeter))
        .child(kind("Infill", inks.infill, ToolpathKind::Infill));
    if has(ToolpathKind::Support) {
        legend = legend.child(kind("Support", inks.support, ToolpathKind::Support));
    }
    if s.fea_reinforce_enabled {
        let on = s
            .layer_toolpath
            .as_ref()
            .is_some_and(|tp| tp.moves.iter().any(|m| m.reinforced));
        legend = legend.child(entry("Reinforced", dot(inks.reinforced, on), on));
    }
    if s.gcode_show_travel {
        legend = legend.child(kind("Travel", inks.travel, ToolpathKind::Travel));
    }
    if s.mouse_ears_enabled && !s.mouse_ear_disks.is_empty() {
        let on = s
            .layer_toolpath
            .as_ref()
            .is_some_and(|tp| tp.layer_index == 0);
        let (fill, ring) = mouse_ear_inks(on, p);
        let mark = ear_disc(Shape::new(), [4.5, 4.5], 3.8, fill, ring).view_box(9.0, 9.0);
        legend = legend.child(
            entry("Mouse ear", canvas(mark).size(9.0, 9.0), on)
                .help("Brim discs on the first layer, there to keep the corners down"),
        );
    }
    legend
        .child(entry("Seam", seam.size(9.0, 9.0), seams))
        .child(entry("Exclusion", zone.size(9.0, 9.0), true))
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

/// Millimetres to points inside a square viewport (Y up).
#[derive(Clone, Copy)]
struct PlateMap {
    center: [f32; 2],
    origin: [f32; 2],
    scale: f32,
}

impl PlateMap {
    /// The whole build plate, drawn `size` points wide.
    fn of_bed(size: f32, plate_mm: [f32; 2]) -> Self {
        Self {
            center: [0.0, 0.0],
            origin: [0.0, size],
            scale: size / plate_mm[0].max(1.0),
        }
    }

    fn at(self, [x, y]: [f32; 2]) -> [f32; 2] {
        [
            self.origin[0] + (x - self.center[0]) * self.scale,
            self.origin[1] - (y - self.center[1]) * self.scale,
        ]
    }

    /// The footprint rectangle as `[x, y, w, h]`.
    fn rect(self, bounds: &Aabb) -> [f32; 4] {
        self.span([bounds.min.x, bounds.min.y, bounds.max.x, bounds.max.y])
    }

    /// A box given as `[min_x, min_y, max_x, max_y]`, as `[x, y, w, h]` on screen.
    fn span(self, [min_x, min_y, max_x, max_y]: [f32; 4]) -> [f32; 4] {
        let [x0, y1] = self.at([min_x, min_y]);
        let [x1, y0] = self.at([max_x, max_y]);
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

    // Bed exclusion zones (Bambu P1S front-left filament cutter & rear purge chute)
    let exclusions: &[BedExclusionZone] = s
        .plate_layout
        .as_ref()
        .map(|pl| pl.exclusion_zones.as_slice())
        .unwrap_or(&s.slice_options.exclusion_zones);
    shape = draw_exclusion_zones(shape, exclusions, size, sx, sy, p);

    if let Some(tp) = &s.layer_toolpath {
        let bed_map = PlateMap::of_bed(size, s.fab.plate_mm);
        shape = draw_mouse_ears(shape, s, tp, bed_map, p);
        // One outline per part: solid enough while it prints, faint once this layer is above it.
        let fits = s.plate_layout.as_ref().is_none_or(|plate| plate.fits);
        for placed in s.plate_layout.iter().flat_map(|plate| &plate.placements) {
            let ink = if !fits {
                p.fail
            } else if is_finished(s, tp, placed) {
                p.text_dim.alpha(0.55)
            } else {
                p.text_muted
            };
            let [x, y, w, h] = bed_map.span(placed.bounds_xy);
            shape = dashed_rect(shape, [x - 4.0, y - 4.0, w + 8.0, h + 8.0], ink);
        }
        return draw_toolpath_moves(shape, tp, bed_map, s.gcode_show_travel, None, p);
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

/// The brim discs that hold the corners down. They are one layer thick: inked on the first layer,
/// and a faint footprint on every layer above it.
fn draw_mouse_ears(
    mut shape: Shape,
    s: &AppState,
    tp: &LayerToolpath,
    map: PlateMap,
    p: &Palette,
) -> Shape {
    let (fill, ring) = mouse_ear_inks(tp.layer_index == 0, p);
    for ear in s.mouse_ear_disks.iter().filter(|_| s.mouse_ears_enabled) {
        shape = ear_disc(
            shape,
            map.at(ear.center_xy),
            ear.radius_mm * map.scale,
            fill,
            ring,
        );
    }
    shape
}

fn mouse_ear_inks(printing: bool, p: &Palette) -> (Color, Color) {
    if printing {
        let ink = p.toolpath_inks().outer;
        (ink.alpha(0.24), ink)
    } else {
        (p.text.alpha(0.07), p.text_muted.alpha(0.75))
    }
}

fn ear_disc(shape: Shape, [x, y]: [f32; 2], r: f32, fill: Color, ring: Color) -> Shape {
    const SIDES: usize = 40;
    let edge = (0..SIDES)
        .map(|k| {
            let (sin, cos) = (k as f32 / SIDES as f32 * std::f32::consts::TAU).sin_cos();
            [x + r * cos, y + r * sin]
        })
        .collect::<Vec<_>>();
    shape
        .rounded_rect([x - r, y - r, r * 2.0, r * 2.0], r, fill)
        .stroke_styled(edge, true, 1.0, StrokeStyle::new(), ring)
}

fn draw_exclusion_zones(
    mut shape: Shape,
    zones: &[BedExclusionZone],
    size: f32,
    sx: f32,
    sy: f32,
    p: &Palette,
) -> Shape {
    for ez in zones {
        let x0 = (ez.min_xy[0] * sx).clamp(0.0, size);
        let x1 = (ez.max_xy[0] * sx).clamp(0.0, size);
        let y0 = (size - ez.max_xy[1] * sy).clamp(0.0, size);
        let y1 = (size - ez.min_xy[1] * sy).clamp(0.0, size);
        let w = x1 - x0;
        let h = y1 - y0;
        if w < 1.0 || h < 1.0 {
            continue;
        }
        shape = exclusion_hatch(shape, [x0, y0, w, h], 8.0, p);
    }
    shape
}

/// No-go area: a faint red ground under 45° hatching. The legend draws the same thing small.
fn exclusion_hatch(mut shape: Shape, [x0, y0, w, h]: [f32; 4], step: f32, p: &Palette) -> Shape {
    let fill = p.fail.alpha(if p.is_dark { 0.13 } else { 0.09 });
    let hatch = p.fail.alpha(if p.is_dark { 0.24 } else { 0.20 });
    let border = p.fail.alpha(if p.is_dark { 0.38 } else { 0.34 });
    let (x1, y1) = (x0 + w, y0 + h);
    shape = shape.rect([x0, y0, w, h], fill);
    let mut d = -h;
    while d < w {
        let ax = (x0 + d).max(x0);
        let ay = y0 + (ax - (x0 + d));
        let bx = (x0 + d + h).min(x1);
        let by = y0 + (bx - (x0 + d));
        if (bx - ax).hypot(by - ay) > 1.5 {
            shape = shape.line([ax, ay], [bx, by], 0.85, LineCap::Butt, hatch);
        }
        d += step;
    }
    shape.stroke_styled(
        vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]],
        true,
        0.9,
        StrokeStyle::new().with_cap(LineCap::Butt),
        border,
    )
}

/// Whether the layer on screen is above the top of this part.
fn is_finished(s: &AppState, tp: &LayerToolpath, placed: &PlatePlacement) -> bool {
    tp.z_mm > s.part_height_mm(placed.part_id)
}

/// An empty outline looks like a fault, so a part that is already done says so in its own.
fn finished_parts(s: &AppState, size: f32, p: &Palette) -> Vec<El> {
    let (Some(tp), Some(plate)) = (&s.layer_toolpath, &s.plate_layout) else {
        return Vec::new();
    };
    let map = PlateMap::of_bed(size, s.fab.plate_mm);
    let layer_h = s.slice_options.layer_height_mm.max(0.05);
    plate
        .placements
        .iter()
        .filter(|placed| is_finished(s, tp, placed))
        .filter_map(|placed| {
            let [x, y, w, h] = map.span(placed.bounds_xy);
            let layers = (s.part_height_mm(placed.part_id) / layer_h).ceil();
            let note = format!("Finished at layer {layers:.0}");
            let widest = (placed.part_name.chars().count() as f32 * MONO_SMALL.size * MONO_ADVANCE)
                .max(note.chars().count() as f32 * META.size * SANS_ADVANCE);
            (widest + 12.0 <= w && h >= 40.0).then(|| {
                col()
                    .key(format!("finished_{}", placed.part_id))
                    .absolute(x, y)
                    .size(w, h)
                    .center()
                    .gap(3.0)
                    .child(text(&placed.part_name).font(MONO_SMALL).color(p.text_muted))
                    .child(text(note).font(META).color(p.text_dim))
            })
        })
        .collect()
}

/// Where this layer puts plastic down, as `[min_x, min_y, max_x, max_y]` in plate millimetres.
fn printed_area<'a>(moves: impl Iterator<Item = &'a ToolpathMove>) -> Option<[f32; 4]> {
    let mut area: Option<[f32; 4]> = None;
    for m in moves.filter(|m| m.kind != ToolpathKind::Travel) {
        let r = m.width_mm * 0.5;
        for [x, y] in [m.from, m.to] {
            let [x0, y0, x1, y1] = area.unwrap_or([x, y, x, y]);
            area = Some([x0.min(x - r), y0.min(y - r), x1.max(x + r), y1.max(y + r)]);
        }
    }
    area
}

fn sample_arc_points(m: &ToolpathMove, map: PlateMap) -> Option<Vec<[f32; 2]>> {
    let ij = m.arc_ij?;
    let cx = m.from[0] + ij[0];
    let cy = m.from[1] + ij[1];
    let r = ij[0].hypot(ij[1]);
    if r < 1e-4 {
        return None;
    }
    let a_start = (m.from[1] - cy).atan2(m.from[0] - cx);
    let a_end = (m.to[1] - cy).atan2(m.to[0] - cx);
    let mut sweep = if m.clockwise {
        a_start - a_end
    } else {
        a_end - a_start
    };
    if sweep <= 1e-4 {
        sweep += std::f32::consts::TAU;
    }
    const SEGMENTS: usize = 24;
    let mut pts = Vec::with_capacity(SEGMENTS + 1);
    for k in 0..=SEGMENTS {
        let t = k as f32 / SEGMENTS as f32;
        let ang = if m.clockwise {
            a_start - sweep * t
        } else {
            a_start + sweep * t
        };
        pts.push(map.at([cx + r * ang.cos(), cy + r * ang.sin()]));
    }
    Some(pts)
}

/// Draws a layer's moves as beads of their real width, so neighbouring walls stay separate lines
/// as soon as there are pixels for it. `window` limits the work to what a detail shows.
fn draw_toolpath_moves(
    mut shape: Shape,
    tp: &LayerToolpath,
    map: PlateMap,
    show_travel: bool,
    window: Option<[f32; 4]>,
    p: &Palette,
) -> Shape {
    let inks = p.toolpath_inks();
    let visible = |m: &ToolpathMove| {
        let Some([x0, y0, x1, y1]) = window else {
            return true;
        };
        // An arc bows out past its end points, at most by its diameter.
        let bow = m.arc_ij.map_or(0.0, |[i, j]| i.hypot(j) * 2.0) + m.width_mm;
        m.from[0].max(m.to[0]) + bow >= x0
            && m.from[0].min(m.to[0]) - bow <= x1
            && m.from[1].max(m.to[1]) + bow >= y0
            && m.from[1].min(m.to[1]) - bow <= y1
    };
    let bead = |m: &ToolpathMove, min: f32| (m.width_mm * map.scale * 0.70).max(min);
    let style = StrokeStyle::new()
        .with_cap(LineCap::Round)
        .with_join(LineJoin::Round);

    // Back to front, so what matters most to a fit ends up on top.
    for (kind, min_width) in [
        (ToolpathKind::Travel, 0.75),
        (ToolpathKind::Support, 0.85),
        (ToolpathKind::Infill, 0.85),
        (ToolpathKind::InnerPerimeter, 0.85),
        (ToolpathKind::OuterPerimeter, 1.3),
        (ToolpathKind::AnalyticBoreArc, 1.7),
    ] {
        if kind == ToolpathKind::Travel && !show_travel {
            continue;
        }
        let ink = toolpath_ink(kind, &inks);
        // Moves that follow on from each other stroke as one line, with one join between them.
        let mut run: Vec<[f32; 2]> = Vec::new();
        let mut run_width = 0.0_f32;
        let mut tail = [f32::NAN; 2];
        let mut flush = |run: &mut Vec<[f32; 2]>, width: f32| {
            if run.len() > 1 {
                let points = std::mem::take(run);
                shape = std::mem::take(&mut shape).stroke_styled(
                    points,
                    false,
                    width,
                    style.clone(),
                    ink,
                );
            }
            run.clear();
        };
        for m in tp.moves.iter().filter(|m| m.kind == kind && visible(m)) {
            let width = if kind == ToolpathKind::Travel {
                min_width
            } else {
                bead(m, min_width)
            };
            let follows = (m.from[0] - tail[0]).hypot(m.from[1] - tail[1]) < 1e-3
                && (width - run_width).abs() < 0.05;
            if !follows {
                flush(&mut run, run_width);
                run.push(map.at(m.from));
                run_width = width;
            }
            match sample_arc_points(m, map) {
                Some(arc) => run.extend(arc.into_iter().skip(1)),
                None => run.push(map.at(m.to)),
            }
            tail = m.to;
        }
        flush(&mut run, run_width);
    }

    // What the stress field added goes over the walls and infill it strengthens.
    let mut r_run: Vec<[f32; 2]> = Vec::new();
    let mut r_width = 0.0_f32;
    let mut r_tail = [f32::NAN; 2];
    let mut flush_r = |run: &mut Vec<[f32; 2]>, width: f32| {
        if run.len() > 1 {
            let points = std::mem::take(run);
            shape = std::mem::take(&mut shape).stroke_styled(
                points,
                false,
                width,
                style.clone(),
                inks.reinforced,
            );
        }
        run.clear();
    };
    for m in tp.moves.iter().filter(|m| m.reinforced && visible(m)) {
        let width = bead(m, 1.55);
        let follows = (m.from[0] - r_tail[0]).hypot(m.from[1] - r_tail[1]) < 1e-3
            && (width - r_width).abs() < 0.05;
        if !follows {
            flush_r(&mut r_run, r_width);
            r_run.push(map.at(m.from));
            r_width = width;
        }
        match sample_arc_points(m, map) {
            Some(arc) => r_run.extend(arc.into_iter().skip(1)),
            None => r_run.push(map.at(m.to)),
        }
        r_tail = m.to;
    }
    flush_r(&mut r_run, r_width);

    let radius = (map.scale * 0.42).clamp(2.3, 4.6);
    for seam in &tp.seams {
        let ink = if seam.protected_avoided {
            p.pass
        } else {
            p.accent
        };
        shape = seam_dot(shape, map.at(seam.pos), radius, ink, p);
    }
    shape
}

fn toolpath_ink(kind: ToolpathKind, inks: &ToolpathInks) -> Color {
    match kind {
        ToolpathKind::OuterPerimeter => inks.outer,
        ToolpathKind::AnalyticBoreArc => inks.arc,
        ToolpathKind::InnerPerimeter => inks.inner,
        ToolpathKind::Infill => inks.infill,
        ToolpathKind::Support => inks.support,
        ToolpathKind::Travel => inks.travel,
    }
}

/// Where a contour starts and ends: an inked dot in a ring that lifts it off the wall beneath.
fn seam_dot(shape: Shape, [x, y]: [f32; 2], radius: f32, ink: Color, p: &Palette) -> Shape {
    let disc = |shape: Shape, r: f32, ink: Color| {
        shape.rounded_rect([x - r, y - r, r * 2.0, r * 2.0], r, ink)
    };
    // Large enough to sit across a wall, it also needs a gap around it to stay a separate mark.
    let shape = if radius > 4.0 {
        disc(shape, radius + 1.2, p.panel)
    } else {
        shape
    };
    disc(disc(shape, radius, p.text), radius * 0.56, ink)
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

/// Narrowest lens that still carries its caption.
const LENS_MIN_W: f32 = 232.0;

/// What the detail lens looks at, in plate millimetres.
struct Detail {
    window: [f32; 4],
    scale: f32,
    /// What the caption measures: the whole print on this layer, or the part of it in view.
    size: [f32; 2],
    /// The bore in view, when the lens closes in on one instead of showing the whole layer.
    face: Option<String>,
}

impl Detail {
    /// Chooses the view for a lens of at most `room` points. The whole layer, if that comes out
    /// large enough to tell walls apart; otherwise the corner of a part and the bore inside it,
    /// where arcs, walls, fill and seams all meet.
    fn choose(
        tp: &LayerToolpath,
        placed: &[PlatePlacement],
        plate_scale: f32,
        room: [f32; 2],
    ) -> Option<Self> {
        const MARGIN: f32 = 1.0;
        const WHOLE: f32 = 2.4;
        const CLOSEST: f32 = 6.0;
        let grow = |[x0, y0, x1, y1]: [f32; 4], by: f32| [x0 - by, y0 - by, x1 + by, y1 + by];
        let fit = |[x0, y0, x1, y1]: [f32; 4]| (room[0] / (x1 - x0)).min(room[1] / (y1 - y0));

        let printed = printed_area(tp.moves.iter())?;
        let all = grow(printed, MARGIN);
        let scale = fit(all).min(plate_scale * CLOSEST);
        if scale >= plate_scale * WHOLE {
            return Some(Self {
                window: all,
                scale,
                size: [printed[2] - printed[0], printed[3] - printed[1]],
                face: None,
            });
        }

        // A part with bores on this layer before one without, then from the left.
        let inside = |[x0, y0, x1, y1]: [f32; 4], m: &ToolpathMove| {
            (x0..=x1).contains(&m.from[0]) && (y0..=y1).contains(&m.from[1])
        };
        let bore_in = |part: [f32; 4]| {
            tp.moves
                .iter()
                .filter(|m| m.kind == ToolpathKind::AnalyticBoreArc && inside(part, m))
                .filter_map(|m| {
                    let [i, j] = m.arc_ij?;
                    let (center, r) = ([m.from[0] + i, m.from[1] + j], i.hypot(j));
                    let away = (center[0] - part[0]).hypot(center[1] - part[3]);
                    Some((away, center, r, m.face_path.clone()))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
        };
        let (part, bore) = placed
            .iter()
            .filter_map(|p| printed_area(tp.moves.iter().filter(|m| inside(p.bounds_xy, m))))
            .map(|part| (part, bore_in(part)))
            .min_by(|(a, a_bore), (b, b_bore)| {
                (a_bore.is_none().cmp(&b_bore.is_none())).then(a[0].total_cmp(&b[0]))
            })?;
        let corner = [part[0], part[3]];

        let limits = (plate_scale * 3.0, plate_scale * CLOSEST);
        // The boss around a bore is a few walls thick, and belongs in the picture with it.
        const BOSS: f32 = 1.4;
        let (mut focus, face) = match bore {
            Some((_, [cx, cy], r, face)) => {
                let reach = r + BOSS;
                let bore = [cx - reach, cy - reach, cx + reach, cy + reach];
                let with_corner = [
                    corner[0].min(bore[0]),
                    bore[1],
                    bore[2],
                    corner[1].max(bore[3]),
                ];
                let focus = if fit(grow(with_corner, MARGIN)) >= limits.0 {
                    with_corner
                } else {
                    bore
                };
                (focus, face)
            }
            None => {
                let reach = room[1] / (plate_scale * 4.5) - MARGIN * 2.0;
                (
                    [corner[0], corner[1] - reach, corner[0] + reach, corner[1]],
                    None,
                )
            }
        };
        focus = grow(focus, MARGIN);
        let scale = fit(focus).clamp(limits.0, limits.1);
        // Fill the lens from the focus towards the middle of the part.
        let lens_w = (room[1] * 2.2).max(LENS_MIN_W).min(room[0]);
        let (w, h) = (lens_w / scale, room[1] / scale);
        Some(Self {
            window: [focus[0], focus[3] - h, focus[0] + w, focus[3]],
            scale,
            size: [w, h],
            face,
        })
    }
}

/// A magnified detail in the empty upper plate. Small parts sit in a few square centimetres of a
/// 256 mm plate, so the plate alone can't show whether a toolpath is right.
fn loupe(s: &AppState, size: f32, p: &Palette) -> Vec<El> {
    const INSET: f32 = 16.0;
    const CAPTION: f32 = 26.0;
    let (Some(tp), Some(plate)) = (&s.layer_toolpath, &s.plate_layout) else {
        return Vec::new();
    };
    if !plate.fits || plate.placements.is_empty() {
        return Vec::new();
    }
    let bed = PlateMap::of_bed(size, s.fab.plate_mm);
    // Between the strip kept clear along the back edge and the first part.
    let back = plate
        .exclusion_zones
        .iter()
        .filter(|zone| zone.max_xy[0] - zone.min_xy[0] > plate.plate_mm[0] * 0.5)
        .map(|zone| bed.at(zone.min_xy)[1])
        .filter(|&y| y < size * 0.5)
        .fold(0.0, f32::max);
    let parts_top = plate
        .placements
        .iter()
        .map(|placed| bed.span(placed.bounds_xy)[1])
        .fold(size, f32::min);
    let top = (back + 11.0).round();
    let room = [
        size - INSET * 2.0,
        (parts_top - 4.0 - 18.0 - top - CAPTION).min(size * 0.36),
    ];
    if room[1] < 52.0 {
        return Vec::new();
    }
    let Some(detail) = Detail::choose(tp, &plate.placements, bed.scale, room) else {
        return Vec::new();
    };

    let [x0, y0, x1, y1] = detail.window;
    let (w, h) = (
        ((x1 - x0) * detail.scale)
            .max(LENS_MIN_W.min(room[0]))
            .round(),
        ((y1 - y0) * detail.scale).round(),
    );
    let left = ((size - w) * 0.5).round();
    let map = PlateMap {
        center: [(x0 + x1) * 0.5, (y0 + y1) * 0.5],
        origin: [w * 0.5, h * 0.5],
        scale: detail.scale,
    };
    // The lens may be wider than what it was asked to show; draw whatever it covers.
    let half = [w * 0.5 / detail.scale, h * 0.5 / detail.scale];
    let covered = [
        map.center[0] - half[0],
        map.center[1] - half[1],
        map.center[0] + half[0],
        map.center[1] + half[1],
    ];

    let bottom = top + h + CAPTION;
    // The leaders end on a frame around what the lens shows, or on a part's own outline when that
    // is the same thing: two lines a hair apart would only look like a mistake.
    let outlined = plate.placements.iter().find(|placed| {
        let sides = placed.bounds_xy.iter().zip(&detail.window);
        sides.into_iter().all(|(a, b)| (a - b).abs() < 1.6)
    });
    let mut leaders = Shape::new();
    let [fx, fy, fw, _] = match outlined {
        Some(placed) => {
            let [x, y, w, h] = bed.span(placed.bounds_xy);
            [x - 4.0, y - 4.0, w + 8.0, h + 8.0]
        }
        None => {
            let [x, y, w, h] = bed.span(detail.window);
            leaders = leaders
                .rect([x, y, w, h], p.text.alpha(0.05))
                .stroke_styled(
                    vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]],
                    true,
                    1.0,
                    StrokeStyle::new().with_join(LineJoin::Miter),
                    p.text.alpha(0.55),
                );
            [x, y, w, h]
        }
    };
    for (from, to) in [(left + 7.0, fx), (left + w - 7.0, fx + fw)] {
        leaders = leaders.line(
            [from, bottom],
            [to, fy],
            1.0,
            LineCap::Butt,
            p.text.alpha(0.24),
        );
    }

    // Up close, only what this layer prints.
    let ears = if tp.layer_index == 0 {
        draw_mouse_ears(Shape::new(), s, tp, map, p)
    } else {
        Shape::new()
    };
    let drawing = draw_toolpath_moves(ears, tp, map, s.gcode_show_travel, Some(covered), p);
    let size_mm = format!("{:.1} × {:.1} mm", detail.size[0], detail.size[1]);
    // A narrow lens names the bore rather than its own size.
    let named = detail
        .face
        .as_ref()
        .map_or(0, |face| face.chars().count() + 2);
    let caption_w = (named + size_mm.chars().count()) as f32 * MONO_SMALL.size * MONO_ADVANCE;
    let show_size = named == 0 || caption_w + 110.0 <= w;
    let mut title = row().gap(8.0).items_baseline().child(
        text(format!("Detail {:.1}×", detail.scale / bed.scale))
            .font(META)
            .color(p.text_dim),
    );
    if let Some(face) = &detail.face {
        title = title.child(face_path(face, p));
    }
    let radius = p.rounded(1.2);
    vec![
        canvas(leaders).absolute(0.0, 0.0).size(size, size),
        col()
            .key("layer_loupe")
            .absolute(left, top)
            .size(w, h + CAPTION)
            .radius(radius)
            .fill(p.panel)
            .border(1.0, p.border_strong)
            .shadow(6.0, 20.0, p.shadow)
            .child(
                el().size(w, h)
                    .clip_rounded(radius)
                    .child(canvas(drawing).absolute(0.0, 0.0).size(w, h)),
            )
            .child(
                row()
                    .w_full()
                    .h(CAPTION)
                    .px(12.0)
                    .items_center()
                    .justify_between()
                    .border_sides([1.0, 0.0, 0.0, 0.0], p.border)
                    .child(title)
                    .children(
                        show_size.then(|| text(size_mm).font(MONO_SMALL).color(p.text_muted)),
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

    // One grid of five for every format, so both rows share their edges. The last button is two
    // cells wide because its name is.
    const EXPORT_GAP: f32 = 6.0;
    let room = frame.content_w() - frame.plate_w() - frame.summary_pad() * 2.0;
    let export_w = (room - EXPORT_GAP * 4.0) / 5.0;
    let format = |key: &'static str, label: &'static str, help: &'static str| {
        soft_button(key, p)
            .w(export_w)
            .h(28.0)
            .help(help)
            .child(text(label).font(LABEL).color(p.text))
    };
    let export = |key: &'static str, label: &'static str, help: &'static str, fmt: &'static str| {
        format(key, label, help).on_press(move |st: &mut AppState| {
            if let Err(err) = st.export_artifact(fmt) {
                st.status_toast = Some(format!("{label} export failed: {err}"));
            }
        })
    };

    let primary = row()
        .key("export_primary_row")
        .w_full()
        .gap(EXPORT_GAP)
        .child(
            soft_button("export_gcode_btn", p)
                .fill(p.text)
                .hover_brightness(1.08)
                .w(0.0)
                .grow(1.0)
                .h(32.0)
                .help("Slice every layer and export Bambu or Klipper G-code")
                .on_press(|st: &mut AppState| {
                    if let Err(err) = st.export_gcode() {
                        st.status_toast = Some(format!("G-code export failed: {err}"));
                    }
                })
                .child(text("Export G-code").font(LABEL).color(p.bg)),
        )
        .child(
            soft_button("export_drawing_pdf_btn", p)
                .w(export_w * 2.0 + EXPORT_GAP)
                .h(32.0)
                .help("Export ISO 128 / ASME Y14.5 2D shop drawing PDF")
                .on_press(|st: &mut AppState| {
                    if let Err(err) = st.export_drawing_pdf() {
                        st.status_toast = Some(format!("Drawing PDF failed: {err}"));
                    }
                })
                .child(text("Drawing PDF").font(LABEL).color(p.text)),
        );
    // The whole model first, then what goes to the shop floor.
    let models = row()
        .key("export_model_formats")
        .w_full()
        .gap(EXPORT_GAP)
        .child(export(
            "export_step_btn",
            "STEP",
            "Exact solid for other CAD tools",
            "step",
        ))
        .child(export(
            "export_ap242_btn",
            "AP242",
            "STEP AP242 with NURBS, PMI and colours",
            "ap242",
        ))
        .child(export(
            "export_3mf_btn",
            "3MF",
            "Mesh for another slicer",
            "3mf",
        ))
        .child(export(
            "export_stl_btn",
            "STL",
            "Plain triangle mesh",
            "stl",
        ))
        .child(export(
            "export_urdf_btn",
            "URDF",
            "Robot description for ROS, Isaac Sim or MuJoCo",
            "urdf",
        ));
    let sheets = row()
        .key("export_shop_formats")
        .w_full()
        .gap(EXPORT_GAP)
        .child(export(
            "export_dxf_btn",
            "DXF",
            "Flat pattern for laser cutting, AutoCAD R12",
            "dxf",
        ))
        .child(export(
            "export_cut_pdf_btn",
            "1:1 PDF",
            "Sheet-metal cut template at true size, on A4",
            "cut-pdf",
        ))
        .child(
            format("export_bom_btn", "BOM", "Bill of materials as TOML").on_press(
                |st: &mut AppState| {
                    if let Err(err) = st.export_bom_file("toml") {
                        st.status_toast = Some(format!("BOM export failed: {err}"));
                    }
                },
            ),
        )
        .child(
            format(
                "export_guide_pdf_btn",
                "Guide PDF",
                "Assembly guide as a printable A4 PDF",
            )
            .w(export_w * 2.0 + EXPORT_GAP)
            .on_press(|st: &mut AppState| {
                if let Err(err) = st.export_guide_pdf() {
                    st.status_toast = Some(format!("Guide PDF failed: {err}"));
                }
            }),
        );

    col()
        .key("build_summary_pane")
        .h_full()
        .min_h(0.0)
        .min_w(0.0)
        .fill(p.sidebar)
        .scroll(ScrollSpec::default())
        .scroll_edge_fade(18.0)
        .px(frame.summary_pad())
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
        .child(metrics.mt(2.0))
        .child(
            row()
                .w_full()
                .h(40.0)
                .mt(10.0)
                .gap(12.0)
                .items_center()
                .justify_between()
                .child(text("G-code").font(TITLE).color(p.text))
                .child(gcode_verdict(s, p)),
        )
        .child(slicer_settings(s, p, frame))
        .children(
            s.orient_rec
                .as_ref()
                .map(|rec| orientation_note(rec, s.fea_result.is_some(), p).mt(9.0)),
        )
        .child(primary.mt(12.0))
        .child(models.mt(EXPORT_GAP))
        .child(sheets.mt(EXPORT_GAP))
        .children(
            s.doc
                .cam_setup
                .is_some()
                .then(|| cam_build_section(s, p))
                .flatten()
                .map(|cam| cam.mt(14.0)),
        )
        .children(harness_build_section(s, p).map(|h| h.mt(12.0)))
        .children(shop_summary(s, p).map(|facts| facts.mt(12.0)))
        .child(bill_of_materials(s, p, frame).mt(18.0))
        .children(
            s.doc
                .cam_setup
                .is_none()
                .then(|| cam_build_section(s, p))
                .flatten()
                .map(|cam| cam.mt(14.0)),
        )
}

/// Interactive CNC CAM bar in Build It for models with machined metal parts or `cam { ... }`.
fn cam_build_section(s: &AppState, p: &Palette) -> Option<El> {
    if !s.has_cam_or_cnc() {
        return None;
    }
    let post_btn = |key: &'static str, label: &'static str, post: CncPostProcessor| {
        choice(key, label, s.cam_post == post, p, move |st| {
            st.set_cam_post(post)
        })
        .px(8.0)
    };
    let post_bar = segmented("cam_post_toggle", p)
        .child(post_btn("cam_post_grbl", "GRBL", CncPostProcessor::Grbl))
        .child(post_btn(
            "cam_post_linuxcnc",
            "LinuxCNC",
            CncPostProcessor::LinuxCnc,
        ))
        .child(post_btn("cam_post_haas", "Haas", CncPostProcessor::HaasNgc))
        .child(post_btn("cam_post_fanuc", "Fanuc", CncPostProcessor::Fanuc));

    let (sev, badge, metrics_line) = match &s.cam_bundle {
        Some(b) => {
            let ver = &b.program.verification;
            let phys = &b.milling_physics;
            let ok = ver.gouge_free && ver.clamp_clear;
            let badge = if ok {
                "0 gouges".to_string()
            } else if !ver.gouge_free {
                format!("#GOUGE! {:.2} mm", ver.max_gouge_mm)
            } else {
                format!("#CLAMP! {} hits", ver.clamp_collisions)
            };
            let line = format!(
                "{:.1} min · MRR {:.1} cm³/min",
                b.program.total_time_min, phys.mrr_cm3_min
            );
            (if ok { Severity::Pass } else { Severity::Fail }, badge, line)
        }
        None => (
            Severity::Warn,
            "Not planned".to_string(),
            "Export or preview to plan the cuts".to_string(),
        ),
    };

    Some(
        col()
            .key("build_cam_section")
            .w_full()
            .px(11.0)
            .py(10.0)
            .gap(8.0)
            .radius(p.rounded(1.2))
            .fill(p.panel)
            .border(1.0, p.border)
            .child(
                row()
                    .w_full()
                    .items_center()
                    .justify_between()
                    .child(text("CNC CAM").font(TITLE_SMALL).color(p.text))
                    .child(
                        row()
                            .gap(5.0)
                            .items_center()
                            .child(severity_glyph(sev, 12.0, p))
                            .child(text(badge).font(MONO_SMALL).color(p.text)),
                    ),
            )
            .child(post_bar)
            .child(
                row()
                    .w_full()
                    .flex_wrap()
                    .gaps(6.0, 8.0)
                    .items_center()
                    .justify_between()
                    .child(text(metrics_line).font(MONO_SMALL).color(p.text_muted))
                    .children(s.cam_bundle.as_ref().map(|b| chatter_badge(b, p))),
            )
            .child(
                row()
                    .w_full()
                    .gap(6.0)
                    .child(
                        soft_button("btn_export_cnc_nc", p)
                            .fill(p.on_panel())
                            .grow(1.0)
                            .w(0.0)
                            .h(28.0)
                            .help("Export CNC .nc G-code and Markdown setup sheet")
                            .on_press(|st: &mut AppState| {
                                if let Err(err) = st.export_cam_gcode() {
                                    st.status_toast = Some(format!("CAM export failed: {err}"));
                                }
                            })
                            .child(text("Export CNC .nc").font(LABEL).color(p.text)),
                    )
                    .child(
                        soft_button("btn_preview_cam_3d", p)
                            .fill(p.on_panel())
                            .grow(1.0)
                            .w(0.0)
                            .h(28.0)
                            .help("Inspect 3D dexel stock removal and colored toolpaths")
                            .on_press(AppState::preview_cam_in_3d)
                            .child(text("Preview Stock 3D").font(LABEL).color(p.text)),
                    ),
            ),
    )
}

/// Whether the heaviest cut runs quietly, and what to change when it does not.
fn chatter_words(phys: &parts_sim::MillingPhysicsReport) -> (Severity, String) {
    // Cut down, never up: 0.97 is not a margin of 1.0, and a depth limit is a limit.
    let floor = |value: f32, steps: f32| (value * steps).floor() / steps;
    let margin = floor(phys.chatter_margin, 10.0);
    if phys.diagnostic.as_deref() == Some("#APPROX!") {
        return (Severity::Warn, "#APPROX! chatter unknown".to_string());
    }
    if phys.chatter_margin >= 1.0 {
        return (Severity::Pass, format!("Stable {margin:.1}×"));
    }
    let fix = match phys.recommended_rpm {
        // No spindle speed clears it, so the cut has to get shallower.
        0 => format!("cut ≤ {:.2} mm", floor(phys.critical_ap_lim_mm, 100.0)),
        rpm if rpm % 1000 == 0 => format!("try {}k RPM", rpm / 1000),
        rpm => format!("try {rpm} RPM"),
    };
    (Severity::Warn, format!("#CHATTER! {margin:.1}× · {fix}"))
}

fn chatter_badge(bundle: &multiphysics::CamSuiteBundle, p: &Palette) -> El {
    let phys = &bundle.milling_physics;
    let (severity, words) = chatter_words(phys);
    let help = if severity == Severity::Pass {
        format!("{} stays below its chatter limit", bundle.analyzed_operation)
    } else if phys.recommended_rpm > 0 {
        format!(
            "{} will chatter at this depth; the suggested speed is stable",
            bundle.analyzed_operation
        )
    } else {
        format!(
            "{} will chatter, and no stable spindle speed was found for this depth",
            bundle.analyzed_operation
        )
    };
    let badge = row()
        .key("cam_chatter_badge")
        .h(20.0)
        .gap(5.0)
        .items_center()
        .help(help)
        .child(severity_glyph(severity, 12.0, p))
        .child(
            text(words)
                .font(MONO_SMALL)
                .color(if severity == Severity::Pass {
                    p.text
                } else {
                    p.warn
                }),
        );
    if severity == Severity::Pass {
        badge
    } else {
        badge.px(7.0).radius(p.rounded(0.8)).fill(p.warn_soft)
    }
}

/// Wire harness cut-list summary in Build It for models declaring `route wire ...`.
fn harness_build_section(s: &AppState, p: &Palette) -> Option<El> {
    let rep = s.harness_report.as_ref()?;
    if rep.wires.is_empty() {
        return None;
    }
    let sev = if rep.all_ok {
        Severity::Pass
    } else {
        Severity::Fail
    };
    let status = if rep.all_ok {
        "bends OK".to_string()
    } else {
        let bent = rep.wires.iter().filter(|w| !w.bend_ok).count();
        let close = rep.wires.iter().filter(|w| !w.clearance_ok).count();
        match (bent, close) {
            (0, 0) => "not cleared".to_string(),
            (0, n) => format!("{n} too close"),
            (n, _) => format!("#BEND! {n} tight"),
        }
    };
    let mut card = col()
        .key("build_harness_section")
        .w_full()
        .px(11.0)
        .py(10.0)
        .gap(5.0)
        .radius(p.rounded(1.2))
        .fill(p.panel)
        .border(1.0, p.border)
        .child(
            row()
                .w_full()
                .items_center()
                .justify_between()
                .child(text("Wire harness").font(TITLE_SMALL).color(p.text))
                .child(
                    row()
                        .gap(5.0)
                        .items_center()
                        .child(severity_glyph(sev, 12.0, p))
                        .child(
                            text(format!(
                                "{} {} · {:.0} mm · {status}",
                                rep.wires.len(),
                                plural(rep.wires.len(), "wire", "wires"),
                                rep.total_length_mm
                            ))
                            .font(MONO_SMALL)
                            .color(p.text),
                        ),
                ),
        );
    for w in &rep.wires {
        let bend_txt = if w.min_achieved_bend_radius_mm >= 500.0 {
            "Straight".to_string()
        } else {
            format!("R{:.1}", w.min_achieved_bend_radius_mm)
        };
        card = card.child(
            row()
                .w_full()
                .gap(8.0)
                .items_baseline()
                .justify_between()
                .child(
                    text(format!("{} ({} AWG)", w.spec.name, w.spec.awg))
                        .font(META)
                        .color(p.text_muted)
                        .truncate_middle()
                        .shrink(),
                )
                .child(
                    text(format!("{:.1} mm · {bend_txt}", w.cut_length_mm))
                        .font(MONO_SMALL)
                        .color(if w.bend_ok && w.clearance_ok {
                            p.text
                        } else {
                            p.fail
                        }),
                ),
        );
    }
    Some(card)
}

/// What the machine shop needs to know, for models with something to machine or to bend. A model
/// that is only printed has neither, and says nothing here.
fn shop_summary(s: &AppState, p: &Palette) -> Option<El> {
    let made = |process: Process| {
        s.mesh
            .parts
            .iter()
            .any(|part| Process::of_part(part) == process)
    };
    let cnc = made(Process::Cnc).then(|| {
        let severity = if s.cnc_dfm.passed {
            Severity::Pass
        } else {
            Severity::Warn
        };
        fact(
            "CNC 3+2 DFM",
            row()
                .gap(6.0)
                .items_center()
                .child(severity_glyph(severity, 12.0, p))
                .child(
                    text(format!(
                        "{:.0}% access · min wall {:.1} mm",
                        s.cnc_dfm.accessible_face_pct, s.cnc_dfm.min_wall_mm
                    ))
                    .font(MONO_SMALL)
                    .color(p.text),
                ),
            p,
        )
    });
    let sheet = made(Process::Sheet).then(|| {
        fact(
            "Sheet unfold",
            text(format!(
                "{:.1} × {:.1} mm · K {:.2}",
                s.sheet_unfold.flat_width_mm,
                s.sheet_unfold.flat_length_mm,
                s.sheet_unfold.k_factor
            ))
            .font(MONO_SMALL)
            .color(p.text),
            p,
        )
    });
    (cnc.is_some() || sheet.is_some()).then(|| {
        col()
            .key("shop_summary")
            .w_full()
            .gap(4.0)
            .children(cnc)
            .children(sheet)
    })
}

/// How the G-code is made: one labelled row per decision, then the two on/off settings.
fn slicer_settings(s: &AppState, p: &Palette, frame: Frame) -> El {
    let opts = &s.slice_options;
    let setting = |label: &'static str, control: El| {
        row()
            .w_full()
            .items_center()
            .child(text(label).w(SETTING_LABEL_W).font(META).color(p.text_dim))
            .child(control)
    };
    let infill = |key: &'static str, label: &'static str, pattern: InfillPattern| {
        choice(key, label, opts.infill_pattern == pattern, p, move |st| {
            st.set_infill_pattern(pattern)
        })
    };
    let support = |key: &'static str, label: &'static str, style: Option<SupportStyle>| {
        let current = opts.supports.then_some(opts.support_style);
        choice(key, label, current == style, p, move |st| {
            st.set_supports(style)
        })
    };
    let seam = |key: &'static str, label: &'static str, style: SeamStyle| {
        choice(key, label, opts.seam_style == style, p, move |st| {
            st.set_seam_style(style)
        })
    };

    let switches = row()
        .gap(2.0)
        .child(
            switch(
                "toggle_travel_btn",
                "Travel",
                "Show moves made without printing",
                s.gcode_show_travel,
                p,
                AppState::toggle_gcode_travel,
            )
            .h(26.0),
        )
        .child(
            switch(
                "toggle_fea_reinforce_btn",
                "FEA reinforce",
                if s.topo_applied {
                    "Denser infill along the load paths applied from Optimize"
                } else {
                    "Add walls and denser infill where the stress field peaks"
                },
                s.fea_reinforce_enabled,
                p,
                AppState::toggle_fea_reinforce,
            )
            .h(26.0),
        );
    let mut seam_row = setting(
        "Seam",
        segmented("seam_style_toggle", p)
            .help("Where each wall starts: one line up the part, or a tapered overlap")
            .child(seam("seam_aligned_btn", "Aligned", SeamStyle::Aligned))
            .child(seam("seam_scarf_btn", "Scarf", SeamStyle::Scarf)),
    );
    // The switches share the last row where there is room, and otherwise start under its control.
    let room = frame.content_w() - frame.plate_w() - frame.summary_pad() * 2.0;
    let mut below = None;
    if room >= 376.0 {
        seam_row = seam_row.child(el().grow(1.0)).child(switches.mr(-8.0));
    } else {
        below = Some(switches.ml(SETTING_LABEL_W - 8.0));
    }

    let infill_row = setting(
        "Infill",
        segmented("infill_pattern_toggle", p)
            .child(infill("infill_gyroid_btn", "Gyroid", InfillPattern::Gyroid))
            .child(infill("infill_grid_btn", "Grid", InfillPattern::Grid)),
    )
    .child(el().grow(1.0))
    .child(
        switch(
            "toggle_pre_warp_btn",
            "Pre-warp",
            "Apply inverse cooling thermal warpage compensation before slicing",
            s.pre_warp_enabled,
            p,
            AppState::toggle_pre_warp,
        )
        .h(26.0)
        .mr(-8.0),
    );
    let support_row = setting(
        "Supports",
        segmented("toggle_supports_btn", p)
            .help("What holds up overhangs while they print")
            .child(support("support_off_btn", "Off", None))
            .child(support(
                "support_grid_btn",
                "Grid",
                Some(SupportStyle::Grid),
            ))
            .child(support(
                "support_tree_btn",
                "Tree",
                Some(SupportStyle::Tree),
            )),
    )
    .child(el().grow(1.0))
    .child(
        switch(
            "toggle_mouse_ears_btn",
            "Mouse ears",
            "Add anti-warp corner brim disks on layer 0",
            s.mouse_ears_enabled,
            p,
            AppState::toggle_mouse_ears,
        )
        .h(26.0)
        .mr(-8.0),
    );

    col()
        .key("slicer_controls")
        .w_full()
        .gap(6.0)
        .child(infill_row)
        .child(support_row)
        .child(seam_row)
        .children(below)
}

/// Which way up to print, in one line: what turning the part gains, and what it costs.
fn orientation_note(rec: &OrientationRecommendation, has_fea: bool, p: &Palette) -> El {
    let (advice, trade) = orientation_advice(rec, has_fea);
    row()
        .key("auto_orient_row")
        .w_full()
        .items_start()
        .help(typographic(&rec.summary))
        .child(
            text("Orientation")
                .w(SETTING_LABEL_W)
                .font(META)
                .color(p.text_dim),
        )
        .child(
            row()
                .w(0.0)
                .grow(1.0)
                .flex_wrap()
                .gaps(2.0, 10.0)
                .items_baseline()
                .justify_between()
                .child(
                    text(advice)
                        .font(META_NUM)
                        .color(p.text)
                        .wrap()
                        .min_w(0.0)
                        .shrink(),
                )
                .children(trade.map(|trade| text(trade).font(META_NUM).color(p.text_muted))),
        )
}

/// The gain first, then whatever gets worse for it: advice that hides its price is not advice.
fn orientation_advice(rec: &OrientationRecommendation, has_fea: bool) -> (String, Option<String>) {
    let (now, best) = (&rec.current, &rec.recommended);
    let name = typographic(best.orientation.label()).replace(['(', ')'], "");
    if !rec.should_reorient {
        return (format!("Keep {}", name.replace("Upright", "upright")), None);
    }
    let (from, to) = (now.overhang_area_mm2, best.overhang_area_mm2);
    let overhangs = format!("overhangs {from:.0} → {to:.0} mm²");
    // Without a stress field the score only reflects the part's shape.
    let gain = (best.z_strength_score / now.z_strength_score.max(0.1) - 1.0) * 100.0;
    let strength = (has_fea && gain.abs() >= 5.0).then(|| {
        let sign = if gain < 0.0 { '−' } else { '+' };
        format!("{sign}{:.0}% strength", gain.abs())
    });
    if from > 5.0 && to < from * 0.85 {
        (format!("{name} cuts {overhangs}"), strength)
    } else if let Some(strength) = strength.filter(|_| gain > 0.0) {
        let worse = to > from + 15.0;
        (
            format!("{name} gives {strength}"),
            worse.then_some(overhangs),
        )
    } else {
        (format!("{name} sits better on the plate"), None)
    }
}

/// What the G-code oracle has checked so far, scope first: one good layer is not a good build.
fn gcode_verdict(s: &AppState, p: &Palette) -> El {
    let strip = row()
        .key("gcode_oracle_summary")
        .min_w(0.0)
        .gap(6.0)
        .items_center();
    let (scope, help, oracle) = if let Some(oracle) = &s.build_oracle {
        (
            "Build".to_string(),
            "Every exported layer was checked",
            oracle,
        )
    } else if let Some(oracle) = &s.gcode_oracle {
        (
            format!("Layer {}", s.plate_layer().index + 1),
            "Only this layer was checked. Export the G-code to check the whole build",
            oracle,
        )
    } else {
        return strip.child(text("Not sliced yet").font(META).color(p.text_dim));
    };
    let (severity, ink) = if oracle.passed {
        (Severity::Pass, p.text_muted)
    } else {
        (Severity::Fail, p.fail)
    };
    let errors = oracle.errors.len();
    let mut facts = Vec::new();
    if oracle.g2_g3_arcs > 0 {
        facts.push(format!(
            "{} G2/G3 {}",
            thousands(oracle.g2_g3_arcs as f32, 0),
            plural(oracle.g2_g3_arcs, "arc", "arcs")
        ));
    }
    facts.push(format!("{errors} {}", plural(errors, "error", "errors")));
    strip
        .help(help)
        .child(severity_glyph(severity, 13.0, p))
        .child(
            row()
                .gap(7.0)
                .items_baseline()
                .child(text(scope).font(META_STRONG).color(p.text))
                .child(text(facts.join(" · ")).font(MONO_SMALL).color(ink)),
        )
}

/// How a row is made and from what. Only a printed part has a layer height.
fn bom_spec(item: &BomRow) -> String {
    let (material, _) = item.spec.split_once(" · ").unwrap_or((&item.spec, ""));
    let process = match item.kind.as_str() {
        "CNC" => Process::Cnc,
        "Sheet" => Process::Sheet,
        "PCB" => Process::Pcb,
        "Printed" => Process::of_made(material, &[&item.part_name]),
        _ => Process::Buy,
    };
    let spec = match process {
        Process::Cnc => material.to_string(),
        // "Sheet · 5052-H32 Aluminum Sheet" would say it twice, and so would "PCB · FR4 PCB".
        Process::Sheet => material.trim_end_matches(" Sheet").to_string(),
        Process::Pcb => material.replace(" PCB", ""),
        Process::Print | Process::Buy | Process::Wire | Process::Tpms | Process::Std => {
            item.spec.clone()
        }
    };
    format!("{} · {spec}", process.label())
}

fn bill_of_materials(s: &AppState, p: &Palette, frame: Frame) -> El {
    const GAP: f32 = 8.0;
    let [qty_w, mass_w, cost_w] = if frame.compact {
        [20.0, 46.0, 46.0]
    } else {
        [20.0, 49.0, 49.0]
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
            .gap(GAP)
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
                .py(7.0)
                .gap(GAP)
                .items_center()
                .border_sides([1.0, 0.0, 0.0, 0.0], p.border)
                .child(
                    col()
                        .grow(1.0)
                        .w(0.0)
                        .min_w(0.0)
                        .gap(2.0)
                        .child(text(&item.part_name).font(BODY).color(p.text).wrap())
                        .child(text(bom_spec(item)).font(META).color(p.text_dim).wrap()),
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
            .gap(GAP)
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

/// A labelled on/off setting. The switch itself is neutral: the accent is for unsaved edits.
fn switch(
    key: &'static str,
    label: &'static str,
    help: &'static str,
    on: bool,
    p: &Palette,
    action: impl Fn(&mut AppState) + 'static,
) -> El {
    const W: f32 = 22.0;
    const H: f32 = 13.0;
    let (track, knob, at) = if on {
        (p.text_muted, p.sidebar, W - H)
    } else {
        (
            p.text.alpha(if p.is_dark { 0.16 } else { 0.20 }),
            p.panel,
            0.0,
        )
    };
    let knob = if on || !p.is_dark { knob } else { p.text_dim };
    let mark = Shape::new()
        .rounded_rect([0.0, 0.0, W, H], H * 0.5, track)
        .rounded_rect([at + 2.0, 2.0, H - 4.0, H - 4.0], H * 0.5 - 2.0, knob);
    quiet_button(key, p)
        .h(28.0)
        .px(8.0)
        .gap(7.0)
        .label(format!("{label}: {}", if on { "on" } else { "off" }))
        .help(help)
        .on_press(action)
        .child(
            text(label)
                .font(META_STRONG)
                .color(if on { p.text } else { p.text_muted }),
        )
        .child(canvas(mark.view_box(W, H)).size(W, H))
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

/// One option of a [`segmented`] control.
fn choice(
    key: &'static str,
    label: &'static str,
    active: bool,
    p: &Palette,
    action: impl Fn(&mut AppState) + 'static,
) -> El {
    pill_button(key, active, p)
        .h(22.0)
        .px(10.0)
        .on_press(action)
        .child(
            text(label)
                .font(META_STRONG)
                .color(if active { p.text } else { p.text_muted }),
        )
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

/// The same sheet with hardly any glass left in it, for small print over a saturated model.
fn floating_solid(content: El, p: &Palette) -> El {
    floating(content, p).fill(p.panel.alpha(SOLID_ALPHA))
}

const SOLID_ALPHA: f32 = 0.96;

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
    Caliper,
    Play,
    Pause,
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
        Glyph::Caliper => {
            shape = shape
                .line([2.4, 8.0], [13.6, 8.0], 1.4, LineCap::Round, ink)
                .line([2.4, 4.0], [2.4, 12.0], 1.5, LineCap::Round, ink)
                .line([13.6, 4.0], [13.6, 12.0], 1.5, LineCap::Round, ink)
                .line([8.0, 5.8], [8.0, 10.2], 1.1, LineCap::Round, ink);
        }
        Glyph::Play => {
            shape = shape.fill(vec![[4.4, 2.6], [13.4, 8.0], [4.4, 13.4]], ink);
        }
        Glyph::Pause => {
            shape = shape
                .rounded_rect([3.6, 2.8, 3.2, 10.4], 0.9, ink)
                .rounded_rect([9.2, 2.8, 3.2, 10.4], 0.9, ink);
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
        DiagnosticCode::Bend => "Bend radius",
        DiagnosticCode::Creepage => "Creepage",
        DiagnosticCode::SketchDof => "Sketch DOF",
        DiagnosticCode::Gouge => "CAM gouge",
        DiagnosticCode::Clamp => "Vise clearance",
        DiagnosticCode::Chatter => "Chatter",
    }
}

/// Checks that a physics solver answers share the fit code, and go by what they simulate.
fn physics_check(chk: &CheckItem) -> Option<&'static str> {
    if chk.code != DiagnosticCode::Fit {
        return None;
    }
    let about = |word: &str| chk.title.contains(word);
    if about("Monte Carlo") {
        Some("Monte Carlo")
    } else if about("thermal budget") {
        Some("SoC thermal")
    } else if about("latch pull") {
        Some("Magnet pull")
    } else {
        None
    }
}

/// The short name of a check. Machining checks share a diagnostic code with assembly retention
/// (and their walls and fits with printed ones), so those go by what their title says they measure.
fn check_kind(chk: &CheckItem) -> &'static str {
    if let Some(name) = physics_check(chk) {
        return name;
    }
    let Some(rest) = chk.title.strip_prefix("CNC ") else {
        return check_name(chk.code);
    };
    let about = |word: &str| rest.contains(word);
    if about("accessib") {
        if chk.calibration.starts_with("3+2") {
            "CNC 3+2 access"
        } else {
            "CNC tool access"
        }
    } else if about("pocket") {
        "CNC pocket L/D"
    } else if about("corner") {
        "CNC corner radius"
    } else if about("wall") {
        "CNC wall"
    } else if about("solid") {
        "CNC solid"
    } else {
        check_name(chk.code)
    }
}

/// Short name for a check, qualified by its face when the same kind of check appears twice.
fn check_label(chk: &CheckItem, all: &[CheckItem]) -> String {
    let name = check_kind(chk);
    let repeated = all.iter().filter(|c| check_kind(c) == name).count() > 1;
    match (&chk.face, repeated) {
        (Some(face), true) => {
            // `mount[fl]` stands for all four mounts, unless another of them has its own row.
            let stem = |face: &str| face.split('[').next().unwrap_or(face).to_string();
            let alone = !all.iter().any(|other| {
                check_kind(other) == name
                    && other
                        .face
                        .as_ref()
                        .is_some_and(|f| f != face && stem(f) == stem(face))
            });
            let shown = if alone { stem(face) } else { face.clone() };
            let leaf = shown.rsplit('.').next().unwrap_or(&shown).replace('_', " ");
            let kind = if name.starts_with("CNC ") || physics_check(chk).is_some() {
                name.to_string()
            } else {
                name.to_lowercase()
            };
            format!("{} {kind}", capitalised(&leaf))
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

/// Sets engine strings properly: real minus signs, ranges, dates, and one clash but two clashes.
fn typographic(raw: &str) -> String {
    let mut count: Option<&str> = None;
    let mut words: Vec<String> = Vec::new();
    for word in raw.split(' ') {
        let bare = word.trim_end_matches([',', '.', ';', ')']);
        if is_iso_date(bare) {
            words.push(format!("{}{}", pretty_date(bare), &word[bare.len()..]));
            continue;
        }
        if !word.is_empty() && word.chars().all(|c| c.is_ascii_digit()) {
            count = Some(word);
        }
        if let Some((stem, ending)) = ["(es)", "(s)"]
            .iter()
            .find_map(|ending| Some((word.split_once(ending)?, *ending)))
        {
            let ending = if count == Some("1") {
                ""
            } else {
                ending.trim_matches(['(', ')'])
            };
            words.push(format!("{}{ending}{}", stem.0, stem.1));
            continue;
        }
        let ranged = match word.split_once("..") {
            // A dash between signed numbers would read as another sign, so those say "to".
            Some((from, to))
                if !from.is_empty() && to.starts_with(|c: char| c.is_ascii_digit()) =>
            {
                if from.starts_with(['+', '-']) {
                    format!("{from} to {to}")
                } else {
                    format!("{from}–{to}")
                }
            }
            Some((from, to)) if !from.is_empty() && !to.is_empty() => format!("{from} to {to}"),
            _ => word.to_string(),
        };
        let mut out = String::with_capacity(ranged.len() + 2);
        let chars: Vec<char> = ranged.chars().collect();
        for (i, ch) in chars.iter().enumerate() {
            let opens = i == 0 || matches!(chars[i - 1], '(' | '[' | ' ' | '±');
            let numeric = chars.get(i + 1).is_some_and(char::is_ascii_digit);
            out.push(if *ch == '-' && opens && numeric {
                '−'
            } else {
                *ch
            });
        }
        words.push(out);
    }
    words.join(" ")
}

/// A fit result taken apart: the bore a caliper would find, and the gap the limit is about.
#[derive(Debug, PartialEq, Eq)]
struct Reading {
    figure: String,
    gap: Option<String>,
}

impl Reading {
    /// Reads `Ø21.80..21.83 mm ([-0.205, -0.166] mm)`; anything without a gap is all figure.
    fn of(raw: &str) -> Self {
        let whole = || Self {
            figure: typographic(raw),
            gap: None,
        };
        // A stackup ends in the band of gaps it saw: `99.98% yield · Cpk 2.56 · [+0.2, +0.3] mm`.
        if let Some((figure, band)) = raw
            .strip_suffix("] mm")
            .and_then(|raw| raw.split_once(" · ["))
            && let Some((low, high)) = band.split_once(", ")
            && let (Ok(low), Ok(high)) = (low.parse(), high.parse())
        {
            return Self {
                figure: typographic(figure),
                gap: Some(format!("{} mm", signed_band(low, high))),
            };
        }
        let Some((figure, note)) = raw
            .strip_suffix(')')
            .and_then(|raw| raw.split_once(" mm ("))
        else {
            return whole();
        };
        let note = note.trim_end_matches(" gap").trim_end_matches(" mm");
        // ISO 286 fits are quoted in whole microns: `[+7, +41 µm]`.
        if let Some((low, high)) = note
            .strip_prefix('[')
            .and_then(|note| note.strip_suffix(" µm]"))
            .and_then(|bounds| bounds.split_once(", "))
        {
            return Self {
                figure: typographic(&format!("{figure} mm")),
                gap: Some(typographic(&format!("{low} to {high} µm"))),
            };
        }
        let bounds = note.trim_matches(['[', ']']).split(", ");
        let Ok(bounds) = bounds.map(str::parse::<f64>).collect::<Result<Vec<_>, _>>() else {
            return whole();
        };
        let gap = match bounds[..] {
            [gap] => signed(gap),
            [low, high] => signed_band(low, high),
            _ => return whole(),
        };
        Self {
            figure: typographic(&format!("{figure} mm")),
            gap: Some(format!("{gap} mm")),
        }
    }
}

/// Rounded outwards, so the range shown never looks safer than the one measured.
fn signed_band(low: f64, high: f64) -> String {
    format!(
        "{} to {}",
        signed((low * 100.0 + 1e-6).floor() / 100.0),
        signed((high * 100.0 - 1e-6).ceil() / 100.0)
    )
}

/// `-0.21` → `−0.21`, `0.05` → `+0.05`.
fn signed(value: f64) -> String {
    let sign = if value < -0.004 { '−' } else { '+' };
    format!("{sign}{:.2}", value.abs())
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

/// Everything up to and including the first number, or range of them, and its unit:
/// `Ø4.00 mm printed` → `Ø4.00 mm`, `+0.04 to +0.24 mm wide` → `+0.04 to +0.24 mm`.
fn leading_quantity(measured: &str) -> String {
    let mut out: Vec<&str> = Vec::new();
    let mut seen_number = false;
    for word in measured.split(' ') {
        if word == "to" && seen_number {
            out.push(word);
            seen_number = false;
            continue;
        }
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
    let full = typographic(raw).replace("([", "(").replace("])", ")");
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

/// What a check that needs attention shows in a narrow row: the number its limit is about, so the
/// two lines can be compared. For a fit that is the gap, for a clash the count.
fn failing_measure(chk: &CheckItem, size: f32, budget: f32) -> String {
    // A stackup is limited by its yield, which it states first.
    if physics_check(chk).is_none()
        && let Some(gap) = Reading::of(&chk.measured).gap
    {
        return gap;
    }
    let shown = fit_measure(&chk.measured, size, budget);
    let facts = typographic(&chk.measured);
    match facts.rsplit_once(" · ") {
        Some((_, clashes)) if chk.code == DiagnosticCode::Clash && !shown.contains(clashes) => {
            clashes.to_string()
        }
        _ => shown,
    }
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
        window(state, size)
    }

    /// Opens a window on `state`. Handing one state from window to window checks many sizes and
    /// themes against a single solved stress field.
    fn window(state: AppState, size: (f32, f32)) -> Runtime<AppState> {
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
                        st.set_tab(tab);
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
        assert_eq!(typographic("Ø3.85..4.15 mm"), "Ø3.85–4.15 mm");
        assert_eq!(typographic("+7.12 mm · 1 clash(es)"), "+7.12 mm · 1 clash");
        assert_eq!(typographic("12 clash(es)"), "12 clashes");
        assert_eq!(typographic("0 unit error(s)"), "0 unit errors");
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
        // A range is one quantity: it never stops at "Ø4.00 to".
        let raw = "Ø4.00..4.04 mm printed";
        assert_eq!(fit_measure(raw, 10.0, 100.0), "Ø4.00–4.04 mm");
        assert_eq!(
            leading_quantity("+0.04 to +0.24 mm wide"),
            "+0.04 to +0.24 mm"
        );
    }

    #[test]
    fn a_fit_is_read_as_a_bore_and_its_gap() {
        let read = |raw: &str| {
            let Reading { figure, gap } = Reading::of(raw);
            (figure, gap.unwrap_or_default())
        };
        let pair = |figure: &str, gap: &str| (figure.to_string(), gap.to_string());
        assert_eq!(
            read("Ø21.80..21.83 mm ([-0.205, -0.166] mm)"),
            pair("Ø21.80–21.83 mm", "−0.21 to −0.16 mm"),
        );
        // 0.039 misses a +0.04 limit, so it must not be rounded into meeting it.
        assert_eq!(
            read("Ø22.04..22.08 mm ([+0.039, +0.241] mm)").1,
            "+0.03 to +0.25 mm"
        );
        assert_eq!(
            read("Ø3.29..3.40 mm ([+0.290, +0.400] mm)").1,
            "+0.29 to +0.40 mm"
        );
        assert_eq!(read("Ø6.5 mm (+0.66 mm gap)"), pair("Ø6.5 mm", "+0.66 mm"));
        assert_eq!(
            read("Ø4.00..4.04 mm printed"),
            pair("Ø4.00–4.04 mm printed", "")
        );
        assert_eq!(read("4 parts · 27.9 cm³"), pair("4 parts · 27.9 cm³", ""));
    }

    /// Every text on screen in `pane` with its box, once its ink is known to fit in there: text
    /// that does not wrap runs straight out of a box that is too narrow for it.
    fn ink(rt: &Runtime<AppState>, pane: &str) -> Vec<(String, [f32; 4])> {
        let mut out = Vec::new();
        for item in rt.elements() {
            let (Some(shown), Some([w, h])) = (&item.text, item.text_size) else {
                continue;
            };
            if item.exiting || shown.trim().is_empty() || !item.path.contains(pane) {
                continue;
            }
            assert!(!item.text_cut, "{shown:?} is cut off in {pane}");
            let [x, y, box_w, box_h] = item.rect;
            assert!(
                w <= box_w + 0.75,
                "{shown:?} needs {w:.1} points and has {box_w:.1} in {pane}"
            );
            out.push((shown.clone(), [x, y, box_w, box_h.max(h)]));
        }
        assert!(!out.is_empty(), "{pane} has text");
        out
    }

    fn assert_no_overlap(rt: &Runtime<AppState>, pane: &str, context: &str) {
        let items = ink(rt, pane);
        for (i, (a, [ax, ay, aw, ah])) in items.iter().enumerate() {
            for (b, [bx, by, bw, bh]) in &items[i + 1..] {
                let across = (ax + aw).min(bx + bw) - ax.max(*bx);
                let down = (ay + ah).min(by + bh) - ay.max(*by);
                assert!(
                    across <= 0.5 || down <= 0.5,
                    "{a:?} runs into {b:?} in {pane}, {context}"
                );
            }
        }
    }

    const DESKS: [(f32, f32); 4] = [
        (960.0, 640.0),
        (1160.0, 720.0),
        (1280.0, 800.0),
        (1720.0, 1040.0),
    ];

    #[test]
    fn a_failing_bearing_fit_keeps_its_columns_apart() {
        for size in DESKS {
            let rt = desk(0, size, |st| {
                st.set_tab(Tab::TryIt);
                st.set_param_exact("bore_d", 21.95);
            });
            let mut checks = rt.state.proof.checks.iter();
            let fit = checks.find(|c| c.code == DiagnosticCode::Fit);
            assert_eq!(fit.expect("a fit check").severity, Severity::Fail);
            for pane in ["proof_audit_table", "sidebar_scroll"] {
                assert_no_overlap(&rt, pane, &format!("#FIT! at {size:?}"));
            }
            let audit = ink(&rt, "proof_audit_table");
            assert!(audit.iter().any(|(t, _)| t == "gap −0.21 to −0.16 mm"));
            assert!(audit.iter().any(|(t, _)| t == "+0.04 to +0.24 mm"));
        }
    }

    /// The longest things the proof engine says, in the states a sample rarely reaches.
    #[test]
    fn every_failing_check_stays_readable() {
        use DiagnosticCode::{Approx, Cal, Clash, Fit, Overhang, Ref, Retain, Solid, Stale, Unit};
        let said = [
            (Cal, "uncalibrated / stale", "Fresh dated coupon required"),
            (
                Cal,
                "no horizontal coupon data",
                "Calibrated horizontal bore required",
            ),
            (Retain, "blocked at +12.4 mm", "≥ 30 mm clear tool access"),
            (Retain, "blocked at +112.4 mm", "≥ 40 mm clear insertion"),
            (Retain, "12.4 mm gap", "≤ 5.0 mm retention contact"),
            (Clash, "+7.12 mm · 14 clash(es)", "≥ +0.50 mm · 0 clashes"),
            (Clash, "12 pair(s) · 10482 tris", "0 clashes"),
            (
                Solid,
                "128 open / 64 non-manifold",
                "0 open/non-manifold edges",
            ),
            (
                Fit,
                "Ø122.05..122.18 mm ([-1.045, -0.984] mm)",
                "+0.04..+0.24 mm",
            ),
            (Ref, "unresolved / ambiguous", "Unique exact face path"),
            (Unit, "3 unit error(s)", "0 unit mismatches"),
            (Stale, "0x00f3a9c1d2e4b586", "0x10f3a9c1d2e4b586"),
            (
                Approx,
                "12 analytic cyl · 148 freeform",
                "Exact analytic B-rep required",
            ),
            (Overhang, "z = 135.85 mm · 1237.3 mm²", "0 floating islands"),
        ];
        for size in DESKS {
            for (code, measured, limit) in said {
                let rt = desk(0, size, |st| {
                    st.set_tab(Tab::TryIt);
                    let mut chk = st.proof.checks[0].clone();
                    chk.code = code;
                    chk.severity = Severity::Fail;
                    chk.title = "Missing horizontal bore calibration".into();
                    chk.face = Some("housing.mounts[left]".into());
                    chk.measured = measured.into();
                    chk.limit = limit.into();
                    // First in the list, so no window scrolls it away.
                    st.proof.checks.insert(0, chk);
                    st.proof.fail_count += 1;
                });
                for pane in ["proof_audit_table", "sidebar_scroll"] {
                    assert_no_overlap(&rt, pane, &format!("{measured:?} at {size:?}"));
                }
            }
        }
    }

    #[test]
    fn sidebar_values_never_stop_mid_phrase() {
        for sample in 0..3 {
            for size in DESKS {
                let rt = desk(sample, size, |_| {});
                assert_no_overlap(&rt, "sidebar_scroll", &format!("sample {sample}"));
                let shown = ink(&rt, "check_row_");
                for (value, _) in &shown {
                    let last = value.split_whitespace().last().unwrap_or_default();
                    assert!(
                        !matches!(last, "to" | "·" | "–" | "=" | "≤" | "≥" | "at"),
                        "{value:?} stops mid-phrase in sample {sample} at {size:?}"
                    );
                }
                for chk in rt
                    .state
                    .proof
                    .checks
                    .iter()
                    .filter(|c| c.measured.contains(".."))
                {
                    let range = Reading::of(&chk.measured).figure.replace(" printed", "");
                    assert!(
                        shown.iter().any(|(value, _)| value.starts_with(&range)),
                        "{range:?} is whole in sample {sample} at {size:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn build_it_labels_never_collide() {
        for sample in 0..3 {
            for size in DESKS {
                for frac in [0.03, 0.2, 0.58, 0.97] {
                    let rt = desk(sample, size, |st| {
                        st.set_tab(Tab::BuildIt);
                        st.toggle_gcode_travel();
                        st.set_layer_frac(frac);
                    });
                    let context = format!("sample {sample}, layer at {frac}, {size:?}");
                    assert_no_overlap(&rt, "build_plate_pane", &context);
                    assert_no_overlap(&rt, "build_summary_pane", &context);
                }
            }
        }
    }

    #[test]
    fn the_plate_counts_the_layers_it_shows() {
        // The lid prints beside the box, so the plate is lower than the closed enclosure.
        let mut rt = desk(2, (1280.0, 800.0), |st| st.set_tab(Tab::BuildIt));
        let layer = rt.state.plate_layer();
        let drawn = rt.state.layer_toolpath.as_ref().expect("a toolpath");
        assert_eq!((layer.index, layer.z_mm), (drawn.layer_index, drawn.z_mm));
        assert!(layer.total < rt.state.fab.total_layers);
        let header = format!("Layer {} of {}", layer.index + 1, layer.total);
        let shown = ink(&rt, "build_plate_pane");
        assert!(shown.iter().any(|(t, _)| *t == header), "{header}");
        assert!(shown.iter().any(|(t, _)| t == "enclosure_lid"));

        for step in [1_isize, -1, 10, -10] {
            let before = rt.state.plate_layer().index as isize;
            rt.update(|st, _| st.step_layer(step));
            assert_eq!(rt.state.plate_layer().index as isize, before + step);
        }
    }

    #[test]
    fn the_lens_finds_something_worth_magnifying_on_every_sample() {
        for (sample, frac, bore) in [
            (0, 0.03, false),
            (0, 0.58, false),
            (1, 0.58, false),
            (2, 0.03, true),
            (2, 0.58, true),
        ] {
            let rt = desk(sample, (1280.0, 800.0), |st| {
                st.set_tab(Tab::BuildIt);
                st.set_layer_frac(frac);
            });
            let st = &rt.state;
            assert!(rt.presented("layer_loupe").is_some(), "sample {sample}");
            let (tp, plate) = (st.layer_toolpath.as_ref(), st.plate_layout.as_ref());
            let (tp, plate) = (tp.expect("toolpath"), plate.expect("plate"));
            let detail = Detail::choose(tp, &plate.placements, 2.0, [480.0, 140.0]);
            let detail = detail.expect("a detail");
            assert!(detail.scale >= 2.0 * 2.4, "walls come apart");
            assert_eq!(detail.face.is_some(), bore, "sample {sample} at {frac}");
            if bore {
                // The whole bore is in the picture, not a slice of it.
                let [x0, y0, x1, y1] = detail.window;
                let whole = tp.moves.iter().any(|m| {
                    m.kind == ToolpathKind::AnalyticBoreArc
                        && m.face_path == detail.face
                        && [m.from, m.to]
                            .iter()
                            .all(|p| p[0] > x0 && p[0] < x1 && p[1] > y0 && p[1] < y1)
                });
                assert!(whole);
            }
        }
    }

    #[test]
    fn a_checked_layer_is_not_called_a_checked_build() {
        let verdict = |rt: &Runtime<AppState>| {
            let words = ink(rt, "gcode_oracle_summary");
            words.into_iter().map(|(t, _)| t).collect::<Vec<_>>()
        };
        let mut rt = desk(0, (1280.0, 800.0), |st| st.set_tab(Tab::BuildIt));
        assert_eq!(verdict(&rt), ["Layer 140", "0 errors"]);

        rt.update(|st, _| {
            st.build_oracle = st.gcode_oracle.clone();
            st.step_layer(1);
        });
        rt.frame(0.016);
        assert_eq!(
            verdict(&rt)[0],
            "Build",
            "scrubbing changes nothing in the build"
        );
        rt.update(|st, _| st.set_infill_pattern(InfillPattern::Grid));
        rt.frame(0.016);
        assert_eq!(
            verdict(&rt)[0],
            "Layer 141",
            "other infill is another build"
        );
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

    const THEMES: [ThemePreset; 4] = [
        ThemePreset::Graphite,
        ThemePreset::Gruvbox,
        ThemePreset::Latte,
        ThemePreset::RosePine,
    ];

    /// `geared-latch.parts` as it opens from disk, with its own pins, on the solved stress field.
    fn latch_bench(size: (f32, f32), setup: impl Fn(&mut AppState)) -> Runtime<AppState> {
        desk(3, size, |st| {
            st.set_tab(Tab::TryIt);
            st.set_latch_angle(45.0);
            st.set_render_mode(RenderMode::FeaStress);
            assert!(st.fea_result.is_some(), "the bench shows a solved field");
            setup(st);
        })
    }

    fn says(rt: &Runtime<AppState>, pane: &str, words: &str) -> bool {
        ink(rt, pane).iter().any(|(shown, _)| shown == words)
    }

    #[test]
    fn both_safety_factors_fit_the_bench() {
        for sample in 0..4 {
            let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
            state.set_tab(Tab::TryIt);
            state.set_render_mode(RenderMode::FeaStress);
            if sample == 3 {
                state.set_latch_angle(45.0);
            }
            assert!(state.fea_result.is_some() && state.try_it_suite.is_some());
            for theme in THEMES {
                for size in [(1160.0, 720.0), (1280.0, 800.0), (1720.0, 1040.0)] {
                    state.apply_theme(theme);
                    let rt = window(state, size);
                    let context = format!("sample {sample}, {}, {size:?}", theme.label());
                    for key in [
                        "try_stats",
                        "gauge_XY",
                        "gauge_Z",
                        "gauge_scale",
                        "try_physics",
                    ] {
                        assert!(
                            inside(&rt, key, "try_bench_pane"),
                            "{key} is cut off: {context}"
                        );
                    }
                    assert_no_overlap(&rt, "try_bench_pane", &context);
                    for title in ["Along layers", "Across layers"] {
                        assert!(says(&rt, "try_bench_pane", title), "{title}: {context}");
                    }

                    // Air under the last line, and the audit starts below the bench.
                    let rect = |key: &str| rt.presented(key).expect("on screen").0;
                    let ([_, top, _, h], [_, y, _, tall]) =
                        (rect("try_bench_pane"), rect("try_physics"));
                    let air = top + h - (y + tall);
                    assert!(air >= 11.5, "{air} points of air, {context}");
                    assert!(rect("proof_audit_table")[1] >= top + h - 0.5, "{context}");
                    state = rt.state;
                }
            }
        }
        // The smallest window still shows both bars and the physics under them.
        let rt = latch_bench((960.0, 640.0), |_| {});
        for key in ["gauge_XY", "gauge_Z", "try_physics"] {
            assert!(inside(&rt, key, "try_bench_pane"), "{key} at 960 × 640");
        }
    }

    #[test]
    fn the_bench_verdict_follows_the_numbers_beside_it() {
        let verdict = |rt: &Runtime<AppState>| ink(rt, "bench_status")[0].0.clone();
        // FlatOnSideY aligns print layers with cam.hook bending so adaptive H8 FEA passes at 35 N
        // while the orientation-blind beam estimate still flags overload.
        let rt = latch_bench((1280.0, 800.0), |st| {
            st.set_fea_orientation(PrintOrientation::FlatOnSideY);
        });
        let fea = rt.state.fea_result.as_ref().expect("a stress field");
        assert!(fea.passed && fea.safety_factor_z > rt.state.sim_target());
        assert!(!rt.state.sim.passed, "the beam estimate disagrees here");
        assert_eq!(verdict(&rt), "Within limits");

        // Every change starts from the same solved bench.
        let (fea, suite) = (rt.state.fea_result.clone(), rt.state.try_it_suite.clone());
        let mut kept = Some(rt.state);
        let mut judged = |change: fn(&mut AppState)| {
            let mut state = kept.take().expect("one bench");
            state.fea_result = fea.clone();
            state.try_it_suite = suite.clone();
            change(&mut state);
            let rt = window(state, (1280.0, 800.0));
            let word = verdict(&rt);
            kept = Some(rt.state);
            word
        };
        fn solve(st: &mut AppState, passed: bool, across_layers: f32) {
            let fea = st.fea_result.as_mut().expect("a stress field");
            (fea.passed, fea.safety_factor_z) = (passed, across_layers);
        }
        assert_eq!(judged(|st| solve(st, false, 1.2)), "Overloaded");
        assert_eq!(judged(|st| solve(st, true, 1.6)), "Below target");
        assert_eq!(
            judged(|st| st.try_it_suite.as_mut().expect("a motion run").passed = false),
            "Motion fails"
        );
        // Without a stress field the bench shows the estimate, and is judged on it.
        assert_eq!(judged(|st| st.fea_result = None), "Overloaded");
        assert_eq!(judged(|st| st.sim.swept_collision = true), "Collision");
    }

    #[test]
    fn summaries_name_a_face_and_not_its_fragments() {
        let latch = AppState::new_with_sample(3, ThemePreset::Graphite);
        assert_eq!(face_title("cam.hook[0]", &latch), "cam.hook");
        assert_eq!(face_title("body.housing[670]", &latch), "body.housing");
        assert_eq!(face_title("cam.hook", &latch), "cam.hook");
        assert_eq!(face_title("", &latch), "");

        // Four bosses, and which one matters.
        let box_ = AppState::new_with_sample(2, ThemePreset::Graphite);
        assert_eq!(face_title("body.boss[0]", &box_), "body.boss[0]");
        assert_eq!(face_title("lid.vent[2][0]", &box_), "lid.vent[2]");
        let block = AppState::new_with_sample(0, ThemePreset::Graphite);
        let left = "housing.mounts[left]";
        assert_eq!(face_title(left, &block), left);

        let rt = latch_bench((1280.0, 800.0), |_| {});
        for pane in ["try_stats", "proof_audit_table"] {
            for (shown, _) in ink(&rt, pane) {
                assert!(!shown.contains('['), "{shown:?} in {pane}");
            }
        }
    }

    #[test]
    fn slicer_settings_stay_readable_in_every_theme() {
        let mut state = AppState::new_with_sample(1, ThemePreset::Graphite);
        state.set_tab(Tab::BuildIt);
        state.set_supports(Some(SupportStyle::Tree));
        state.set_seam_style(SeamStyle::Scarf);
        state.toggle_fea_reinforce();
        for theme in THEMES {
            for size in DESKS {
                for travel in [false, true] {
                    state.apply_theme(theme);
                    state.gcode_show_travel = travel;
                    let rt = window(state, size);
                    let context = format!("{}, travel {travel}, {size:?}", theme.label());
                    for pane in ["build_summary_pane", "build_plate_pane"] {
                        assert_no_overlap(&rt, pane, &context);
                    }
                    let shown = ink(&rt, "slicer_controls");
                    let words: Vec<&str> = shown.iter().map(|(t, _)| t.as_str()).collect();
                    for label in ["Infill", "Supports", "Seam", "Travel", "FEA reinforce"] {
                        assert!(words.contains(&label), "{label}: {context}");
                    }
                    assert!(says(&rt, "toolpath_legend", "Reinforced"), "{context}");
                    for key in [
                        "auto_orient_row",
                        "export_gcode_btn",
                        "export_guide_pdf_btn",
                    ] {
                        assert!(inside(&rt, key, "build_summary_pane"), "{key}: {context}");
                    }
                    // Everything in the summary keeps to its column, side to side.
                    let ([x, _, w, _], _) = rt.presented("build_summary_pane").expect("summary");
                    for (word, [at, _, wide, _]) in ink(&rt, "build_summary_pane") {
                        assert!(
                            at >= x && at + wide <= x + w - 17.5,
                            "{word:?} leaves its column: {context}"
                        );
                    }
                    state = rt.state;
                }
            }
        }
    }

    #[test]
    fn supports_are_one_choice_of_three() {
        let mut rt = desk(1, (1280.0, 800.0), |st| st.set_tab(Tab::BuildIt));
        for (key, on, style) in [
            ("support_tree_btn", true, SupportStyle::Tree),
            // Switching off remembers the style.
            ("support_off_btn", false, SupportStyle::Tree),
            ("support_grid_btn", true, SupportStyle::Grid),
        ] {
            let at = center(&rt, key);
            rt.update(|st, _| st.build_oracle = st.gcode_oracle.clone());
            drag(&mut rt, at, at);
            let opts = &rt.state.slice_options;
            assert_eq!((opts.supports, opts.support_style), (on, style), "{key}");
            assert!(rt.state.build_oracle.is_none(), "{key} is another build");
            let moves = &rt.state.layer_toolpath.as_ref().expect("a layer").moves;
            let drawn = moves.iter().any(|m| m.kind == ToolpathKind::Support);
            assert!(on || !drawn, "no supports are drawn when they are off");
        }
    }

    #[test]
    fn orientation_advice_names_its_price() {
        let state = AppState::new_with_sample(1, ThemePreset::Graphite);
        let mut rec = parts_fab::recommend_orientation(&state.mesh, &[]);
        rec.should_reorient = true;
        rec.recommended.orientation = parts_fab::BuildOrientation::SidePosY;
        let mut advise = |overhangs: [f32; 2], strength: [f32; 2], has_fea: bool| {
            (
                rec.current.overhang_area_mm2,
                rec.recommended.overhang_area_mm2,
            ) = (overhangs[0], overhangs[1]);
            (
                rec.current.z_strength_score,
                rec.recommended.z_strength_score,
            ) = (strength[0], strength[1]);
            let (advice, trade) = orientation_advice(&rec, has_fea);
            (advice, trade.unwrap_or_default())
        };
        let cut = "Side +Y cuts overhangs 1033 → 119 mm²";
        let pair = |a: &str, b: &str| (a.to_string(), b.to_string());
        assert_eq!(
            advise([1033.0, 119.0], [1.0, 0.85], true),
            pair(cut, "−15% strength")
        );
        assert_eq!(advise([1033.0, 119.0], [1.0, 0.85], false), pair(cut, ""));
        assert_eq!(
            advise([20.0, 140.0], [0.6, 0.9], true),
            pair("Side +Y gives +50% strength", "overhangs 20 → 140 mm²")
        );
        rec.should_reorient = false;
        rec.recommended = rec.candidates[0].clone();
        rec.recommended.orientation = parts_fab::BuildOrientation::UprightPosZ;
        assert_eq!(
            orientation_advice(&rec, true),
            ("Keep upright +Z".to_string(), None)
        );
    }

    #[test]
    fn pins_start_above_the_fold_with_every_model_listed() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../samples");
        for name in ["cable-clip", "geared-latch"] {
            let path = samples.join(format!("{name}.parts"));
            let mut state = AppState::from_target(path.to_str(), ThemePreset::Graphite)
                .expect("the sample opens");
            for tab in Tab::ALL {
                state.set_tab(tab);
                let rt = window(state, (1280.0, 800.0));
                assert!(rt.presented("model_pick_3").is_some());
                assert_no_overlap(&rt, "sidebar_scroll", &format!("{name}, {}", tab.label()));
                let rect = |key: &str| rt.presented(key).expect("on screen").0;
                let ([_, top, _, h], [_, y, _, _]) = (rect("sidebar_scroll"), rect("pin_row_0"));
                // The heading, and the face the first pin is on.
                assert!(
                    y + 20.0 <= top + h,
                    "the first pin of {name} is below the fold in {}",
                    tab.label()
                );
                state = rt.state;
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

    /// Windows the servo bracket is checked at: the default, a small desktop, the smallest.
    const BRACKET_DESKS: [(f32, f32); 3] = [(1280.0, 800.0), (1100.0, 720.0), (960.0, 640.0)];

    #[test]
    fn eleven_parameters_never_touch() {
        let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
        assert_eq!(state.doc.params.len(), 11);
        for edited in [false, true] {
            if edited {
                // The widest values, and `Keep` and `Reset` on screen.
                for spec in state.doc.params.clone() {
                    state.overrides.insert(spec.name, spec.max);
                }
            }
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("edited {edited}, {size:?}");
                assert_no_overlap(&rt, "params_dock", &context);

                let mut boxes = Vec::new();
                for idx in 0..11 {
                    // Label and value keep a clear gap inside the tile, and stay inside it.
                    let card = format!("param_card_{idx}");
                    let ([x, y, w, h], _) = rt.presented(&card).expect("a tile");
                    let mut words = ink(&rt, "params_dock");
                    words.retain(|(_, [tx, ty, _, _])| {
                        (x..x + w).contains(tx) && (y..y + h).contains(ty)
                    });
                    let [(label, [lx, _, lw, _]), (value, [vx, _, vw, _])] = &words[..] else {
                        panic!("{card} shows a label and a value: {words:?}");
                    };
                    assert!(!label.contains('…'), "{label:?} is cut, {context}");
                    assert!(
                        vx - (lx + lw) >= 6.0,
                        "{label:?} meets {value:?}, {context}"
                    );
                    assert!(*lx >= x && vx + vw <= x + w + 0.5, "{card}, {context}");
                    boxes.push([x, y, w, h]);
                }
                for pair in boxes.windows(2) {
                    let ([ax, ay, aw, _], [bx, by, _, _]) = (pair[0], pair[1]);
                    assert!((ay - by).abs() > 1.0 || bx - (ax + aw) >= 16.0, "{context}");
                }

                // Two rows at most, so the model keeps its height.
                let ([_, _, _, tall], _) = rt.presented("params_dock").expect("the rail");
                assert!(tall <= 124.0, "the rail takes {tall}, {context}");
                if size.0 >= 1280.0 {
                    assert!(
                        inside(&rt, "param_card_10", "params_dock"),
                        "a default window shows every parameter at once"
                    );
                }
                let actions = if edited {
                    "param_actions"
                } else {
                    "param_synced"
                };
                assert!(inside(&rt, actions, "params_dock"), "{context}");
                state = rt.state;
            }
        }
    }

    #[test]
    fn long_parameter_labels_drop_their_qualifiers_first() {
        let size = META.size;
        assert_eq!(
            fit_label("5052-H32 sheet thickness", size, 95.0),
            "Sheet thickness"
        );
        assert_eq!(
            fit_label("H7/g6 bearing bore Ø", size, 90.0),
            "Bearing bore Ø"
        );
        assert_eq!(fit_label("Base length", size, 200.0), "Base length");
        assert_eq!(fit_label("wall", size, 1.0), "wall");
        assert_eq!(
            [0.05, 0.25, 0.2, 0.5, 1.0].map(step_decimals),
            [2, 2, 1, 1, 0]
        );
    }

    #[test]
    fn hybrid_parts_say_how_they_are_made() {
        let process = |material, name| Process::of_made(material, &[name]);
        assert_eq!(process("6061-T6 Aluminum", "cnc_base"), Process::Cnc);
        assert_eq!(process("5052-H32 Aluminum Sheet", "gusset"), Process::Sheet);
        assert_eq!(process("304 Stainless Steel", "plate"), Process::Cnc);
        assert_eq!(process("PETG", "sheet_holder"), Process::Print);
        assert_eq!(process("Steel-filled PLA", "knob"), Process::Print);
        assert_eq!(process("FR4 PCB / Silicon", "pcb_soc"), Process::Pcb);
        assert_eq!(process("FR-4 laminate", "driver"), Process::Pcb);
        // A printed holder for a board is still printed.
        assert_eq!(process("PETG", "pcb_tray"), Process::Print);

        let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let made: Vec<String> = part_rows(&rt.state)
                .iter()
                .map(|members| ink(&rt, &format!("part_row_{}", members[0])))
                .map(|words| words[words.len() - 2].0.clone())
                .collect();
            assert_eq!(made, ["CNC", "Sheet", "Buy", "Buy", "Print"], "{size:?}");
            for label in ["CNC 3+2 access", "CNC pocket L/D", "Retention"] {
                assert!(says(&rt, "sidebar_scroll", label), "{label}, {size:?}");
            }
            assert_no_overlap(&rt, "sidebar_scroll", &format!("{size:?}"));
            state = rt.state;
        }
    }

    #[test]
    fn the_servo_bench_opens_at_its_declared_load() {
        let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
        assert_eq!(state.sim_inputs.load_n, 120.0);
        assert_eq!(state.max_load_n(), 300.0);
        state.set_tab(Tab::TryIt);
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("{}, {size:?}", theme.label());
                assert!(says(&rt, "bench_load", "120"), "{context}");
                assert_no_overlap(&rt, "try_bench_pane", &context);
                assert_no_overlap(&rt, "proof_audit_table", &context);
                // The table gives the short name, or the full title where all of them fit.
                for (label, title) in [
                    ("CNC 3+2 access", "CNC tool accessibility"),
                    ("CNC pocket L/D", "CNC pocket depth aspect ratio (L/D)"),
                ] {
                    let named = |name| says(&rt, "proof_audit_table", name);
                    assert!(named(label) || named(title), "{label}, {context}");
                }
                if size.0 >= 1160.0 {
                    // The face reads in full: nothing is taken out of its middle.
                    for path in ["cnc_base.bearing_bore", "cnc_base.pocket_left"] {
                        assert!(says(&rt, "proof_audit_table", path), "{path}, {context}");
                    }
                }
                state = rt.state;
            }
        }
        // Lighter rules keep the default push, and a model never inherits the last one's load.
        for sample in 0..4 {
            state.switch_model(sample);
            assert_eq!(state.sim_inputs.load_n, 35.0, "sample {sample}");
            assert_eq!(state.max_load_n(), 120.0, "sample {sample}");
        }
        state.switch_model(4);
        assert_eq!(state.sim_inputs.load_n, 120.0);
    }

    #[test]
    fn the_servo_build_summary_is_never_clipped() {
        let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
        state.set_tab(Tab::BuildIt);
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("{}, {size:?}", theme.label());
                assert_no_overlap(&rt, "build_summary_pane", &context);
                let ([x, _, w, _], _) = rt.presented("build_summary_pane").expect("summary");
                for (word, [at, _, wide, _]) in ink(&rt, "build_summary_pane") {
                    assert!(
                        at >= x && at + wide <= x + w - 17.5,
                        "{word:?} leaves its column: {context}"
                    );
                }
                for format in [
                    "STEP",
                    "AP242",
                    "3MF",
                    "STL",
                    "DXF",
                    "1:1 PDF",
                    "URDF",
                    "BOM",
                    "Guide PDF",
                ] {
                    assert!(
                        says(&rt, "build_summary_pane", format),
                        "{format}: {context}"
                    );
                }
                for spec in [
                    "CNC · 6061-T6 Aluminum",
                    "Sheet · 5052-H32 Aluminum",
                    "Print · PA12-CF · 0.20 mm",
                ] {
                    assert!(says(&rt, "bom_table", spec), "{spec}: {context}");
                }
                assert!(inside(&rt, "export_guide_pdf_btn", "build_summary_pane"));
                if size.1 >= 800.0 {
                    // Every line of the bill is on screen without a scroll.
                    assert!(inside(&rt, "bom_row_4", "build_summary_pane"), "{context}");
                }
                state = rt.state;
            }
        }
        // A model that is only printed has no shop facts to show.
        let rt = desk(0, (1280.0, 800.0), |st| st.set_tab(Tab::BuildIt));
        assert!(rt.presented("shop_summary").is_none());
    }

    const POD: usize = 5;
    const ROVER: usize = 6;


    /// Every sample in every theme at the three window sizes, one sample to a test so they run
    /// side by side.
    fn sidebar_stays_readable(sample: usize) {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("sample {sample}, {}, {size:?}", theme.label());
                assert_no_overlap(&rt, "sidebar_scroll", &context);
                let ([x, _, w, _], _) = rt.presented("sidebar_scroll").expect("the sidebar");
                for (word, [at, _, wide, _]) in ink(&rt, "sidebar_scroll") {
                    assert!(
                        at >= x + 7.5 && at + wide <= x + w - 7.5,
                        "{word:?} leaves the sidebar: {context}"
                    );
                }
                for title in ["MODELS", "PARTS", "CHECKS", "PINS"] {
                    let shown = ink(&rt, "sidebar_scroll");
                    assert!(
                        shown.iter().any(|(t, _)| t.to_uppercase() == title),
                        "{title} is listed: {context}"
                    );
                }
                assert!(rt.presented("model_pick_5").is_some(), "{context}");
                if size.1 >= 800.0 {
                    let rect = |key: &str| rt.presented(key).expect("on screen").0;
                    let ([_, top, _, h], [_, y, _, _]) =
                        (rect("sidebar_scroll"), rect("pin_row_0"));
                    assert!(
                        y + 20.0 <= top + h,
                        "the first pin starts in view: {context}"
                    );
                }
                state = rt.state;
            }
        }
    }

    #[test]
    fn bearing_block_sidebar_stays_readable() {
        sidebar_stays_readable(0);
    }

    #[test]
    fn cable_clip_sidebar_stays_readable() {
        sidebar_stays_readable(1);
    }

    #[test]
    fn enclosure_sidebar_stays_readable() {
        sidebar_stays_readable(2);
    }

    #[test]
    fn geared_latch_sidebar_stays_readable() {
        sidebar_stays_readable(3);
    }

    #[test]
    fn servo_bracket_sidebar_stays_readable() {
        sidebar_stays_readable(4);
    }

    #[test]
    fn actuator_pod_sidebar_stays_readable() {
        sidebar_stays_readable(POD);
    }

    #[test]
    fn the_pod_names_its_processes_and_its_physics() {
        let mut state = AppState::new_with_sample(POD, ThemePreset::Graphite);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let made: Vec<String> = part_rows(&rt.state)
                .iter()
                .map(|members| ink(&rt, &format!("part_row_{}", members[0])))
                .map(|words| words[words.len() - 2].0.clone())
                .collect();
            assert_eq!(
                made,
                ["Print", "CNC", "PCB", "Buy", "Print", "Buy", "Buy"],
                "{size:?}"
            );
            state = rt.state;
        }
        let checks = &state.proof.checks;
        let labels: Vec<String> = checks.iter().map(|c| check_label(c, checks)).collect();
        for label in [
            "Mount fit",
            "Magnet fit",
            "Monte Carlo",
            "SoC thermal",
            "Magnet pull",
        ] {
            let named = labels.iter().filter(|l| *l == label).count();
            assert_eq!(named, 1, "{label} in {labels:?}");
        }

        let board = state.fab.bom.iter().find(|row| row.spec.contains("FR4"));
        assert_eq!(
            bom_spec(board.expect("a board on the bill")),
            "PCB · FR4 / Silicon"
        );
    }

    #[test]
    fn mounts_with_their_own_rows_keep_their_index() {
        let state = AppState::new_with_sample(POD, ThemePreset::Graphite);
        let mut checks = state.proof.checks.clone();
        let at = |face: &str| {
            let is = |c: &CheckItem| c.face.as_deref() == Some(face);
            state.proof.checks.iter().position(is).expect("a check")
        };
        let mut other = checks[at("pod_housing.mount[fl]")].clone();
        other.face = Some("pod_housing.mount[fr]".into());
        checks.push(other);
        let first = &checks[at("pod_housing.mount[fl]")];
        assert_eq!(check_label(first, &checks), "Mount[fl] fit");
    }

    #[test]
    fn a_stackup_reads_as_its_yield_and_its_gap() {
        let raw = "99.98% yield · Cpk 1.21 · [-0.041, +0.340] mm";
        let reading = Reading::of(raw);
        assert_eq!(reading.figure, "99.98% yield · Cpk 1.21");
        assert_eq!(reading.gap.as_deref(), Some("−0.05 to +0.34 mm"));

        // One that fails is shown by the yield its limit is about.
        let state = AppState::new_with_sample(POD, ThemePreset::Graphite);
        let is_stackup = |c: &&CheckItem| physics_check(c) == Some("Monte Carlo");
        let mut chk = state.proof.checks.iter().find(is_stackup).unwrap().clone();
        chk.severity = Severity::Fail;
        chk.measured = raw.into();
        let shown = failing_measure(&chk, MONO_SMALL.size, 100.0);
        assert!(shown.starts_with("99.98%"), "{shown}");
    }

    /// The pod's bench at every size and theme, then the field switcher, on one solved state.
    #[test]
    fn the_pod_bench_reads_out_its_physics_and_switches_fields() {
        let mut state = AppState::new_with_sample(POD, ThemePreset::Graphite);
        state.set_tab(Tab::TryIt);
        state.set_render_mode(RenderMode::Thermal);
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("{}, {size:?}", theme.label());
                for key in [
                    "bench_load",
                    "try_stats",
                    "gauge_XY",
                    "gauge_Z",
                    "try_field_toggle",
                    "try_physics_readouts",
                    "try_top_lever",
                ] {
                    assert!(inside(&rt, key, "try_bench_pane"), "{key}: {context}");
                }
                for pane in ["try_bench_pane", "proof_audit_table"] {
                    assert_no_overlap(&rt, pane, &context);
                }
                // The bench ends in clear air, and its figures keep a gap between them.
                let rect = |key: &str| rt.presented(key).expect("on screen").0;
                let ([_, top, _, h], [_, y, _, tall]) =
                    (rect("try_bench_pane"), rect("try_top_lever"));
                assert!(top + h - (y + tall) >= 9.5, "{context}");
                let mut columns = ink(&rt, "try_physics_readouts");
                assert_eq!(columns.len(), 15, "five figures: {columns:?}");
                columns.sort_by(|(_, a), (_, b)| (a[1], a[0]).partial_cmp(&(b[1], b[0])).unwrap());
                for pair in columns.windows(2) {
                    let ((a, [ax, ay, aw, _]), (b, [bx, by, _, _])) = (&pair[0], &pair[1]);
                    assert!(
                        (ay - by).abs() > 1.0 || bx - (ax + aw) >= 5.0,
                        "{a:?} crowds {b:?}: {context}"
                    );
                }
                for figure in ["66.6 °C", "682 Hz", "3.66×", "7.6 N", "100.0%"] {
                    assert!(
                        says(&rt, "try_physics_readouts", figure),
                        "{figure}: {context}"
                    );
                }
                assert!(says(&rt, "try_top_lever", "wall +2.9 SF/mm"), "{context}");
                state = rt.state;
            }
        }

        let mut rt = window(state, (1280.0, 800.0));
        for (key, mode) in [
            ("btn_try_fea_stress", RenderMode::FeaStress),
            ("try_field_thermal", RenderMode::Thermal),
            ("try_field_flow", RenderMode::FlowVelocity),
            ("try_field_modal", RenderMode::ModalMode),
        ] {
            let at = center(&rt, key);
            drag(&mut rt, at, at);
            assert_eq!(rt.state.render_mode(), mode, "{key} colours the model");
            let field = rt
                .state
                .viewport
                .lock()
                .expect("viewport")
                .stress_values
                .clone();
            assert_eq!(
                field.expect("a field to colour by").len(),
                rt.state.mesh.vertices.len(),
                "{key}"
            );
        }
        let at = center(&rt, "try_field_modal");
        drag(&mut rt, at, at);
        assert_eq!(rt.state.render_mode(), RenderMode::Shaded);

        // The word at the top answers for the declared physics too.
        let mut state = rt.state;
        assert_eq!(bench_verdict(&state, 2.0).0, "Within limits");
        state
            .cht_report
            .as_mut()
            .expect("a thermal result")
            .max_soc_c = 91.0;
        assert_eq!(
            bench_verdict(&state, 2.0),
            ("Misses a rule", Severity::Fail)
        );
    }

    #[test]
    fn a_bench_without_heat_or_magnets_does_not_invent_them() {
        let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
        state.set_tab(Tab::TryIt);
        // Switching to Thermal or Flow on a non-thermal model must NEVER fabricate a fake 6 W heatmap.
        state.set_render_mode(RenderMode::Thermal);
        assert!(state.cht_report.is_none());
        assert!(state.cfd_report.is_none());
        assert!(
            state
                .viewport
                .lock()
                .expect("viewport")
                .stress_values
                .is_none()
        );
        let rt = window(state, (1280.0, 800.0));
        assert!(
            says(
                &rt,
                "mode_legend",
                "No heat source declared — add `heat 10 W on face`"
            ),
            "expected honest no-heat-source legend pill"
        );
        let shown = ink(&rt, "try_physics_readouts");
        for label in ["Thermal", "Magnet"] {
            assert!(!shown.iter().any(|(t, _)| t == label), "{label}: {shown:?}");
        }
        assert!(shown.iter().any(|(t, _)| t == "Modal f₁"));
    }

    #[test]
    fn the_pods_physics_rules_are_answered_in_the_code() {
        let mut state = AppState::new_with_sample(POD, ThemePreset::Gruvbox);
        // Nothing is solved yet, and unknown never reads as a pass.
        let rule = "must resonate above 180 Hz";
        assert_eq!(must_result(rule, &state).severity, None);

        state.set_tab(Tab::Code);
        let expected = [
            ("must keep pcb_soc.die below 75 C", "66.6 °C"),
            ("must keep pod_housing.wall below 60 C", "31.0 °C"),
            ("must keep warp below 0.25 mm", "0.18 mm"),
            ("must resonate above 180 Hz", "682 Hz"),
            ("must survive drop 1.5 m onto concrete", "3.66×"),
            ("must pull 2.0 N on mag_lid.magnet", "7.6 N"),
            ("must assemble 99.5% across 15..55 C", "100.0%"),
        ];
        for (rule, figure) in expected {
            assert!(state.doc.source.contains(rule), "{rule} is in the sample");
            let result = must_result(rule, &state);
            assert_eq!(result.severity, Some(Severity::Pass), "{rule}");
            assert_eq!(result.evidence, figure, "{rule}");
        }
        for line in state.doc.source.lines().filter(|l| l.starts_with("must ")) {
            assert!(must_result(line, &state).severity.is_some(), "{line}");
        }

        // Limits are the line's own, and what no solver models stays unanswered.
        let judged = |rule: &str| must_result(rule, &state).severity;
        for rule in [
            "must keep pcb_soc.die below 50 C",
            "must keep pod_housing.wall below 30 C",
            "must keep warp below 0.1 mm",
            "must resonate above 900 Hz",
            "must pull 9 N on mag_lid.magnet",
        ] {
            assert_eq!(judged(rule), Some(Severity::Fail), "{rule}");
        }
        for rule in [
            "must keep pod_housing.wall below 340 K",
            "must keep intake_fan.hub below 60 C",
            "must survive drop 3 m onto concrete",
            "must survive drop 1.5 m onto gravel",
            "must pull 2.0 N on mag_lid.top",
            "must assemble 99.5% across -40..85 C",
        ] {
            assert_eq!(judged(rule), None, "{rule}");
        }

        // Tall enough to show every rule at once.
        let rt = window(state, (1280.0, 1200.0));
        let shown = ink(&rt, "code_scroll");
        for (rule, figure) in expected {
            assert!(shown.iter().any(|(t, _)| t == figure), "{rule}: {figure}");
        }
        assert!(!shown.iter().any(|(t, _)| t == "NOT CHECKED"));
        assert_no_overlap(&rt, "code_scroll", "the pod's rules");
    }

    #[test]
    fn physics_declarations_and_units_are_highlighted() {
        let p = ThemePreset::Gruvbox.resolve();
        let keyword = blend(p.text_muted, p.info, 0.45);
        let ink_of = |line: &str, word: &str| {
            let at = line.find(word).expect("the word is on the line") as u32;
            tokenize_parts_line(line, &p)
                .into_iter()
                .find(|span| span.start == at && span.end == at + word.len() as u32)
                .and_then(|span| span.color)
        };
        for (line, word) in [
            ("heat   15 W on pcb_soc.die", "heat"),
            ("fan    4010 on pod_housing.intake, flow: 6.5 cfm", "fan"),
            ("magnet \"N52 6x3\" in mag_lid.magnet", "magnet"),
            ("motor  \"NEMA17-42mm\" on pod_housing.flange", "motor"),
        ] {
            assert_eq!(ink_of(line, word), Some(keyword), "{word}");
        }
        for (line, unit) in [
            ("heat   15 W on pcb_soc.die", "W"),
            ("fan 4010 on pod.intake, flow: 6.5 cfm", "cfm"),
            ("must resonate above 180 Hz", "Hz"),
            ("must keep pcb_soc.die below 75 C", "C"),
            ("motor \"NEMA17\" on pod.flange, torque: 0.45 N*m", "N*m"),
            ("must survive drop 1.5 m onto concrete", "m "),
            ("param fin_count = 6 fins in 3..12", "fins"),
        ] {
            let unit = unit.trim_end();
            let line = line.replace("must survive", "MUST");
            assert_eq!(ink_of(&line, unit), Some(p.text_dim), "{unit} in {line}");
        }
        // The same words as names stay at full strength.
        assert_eq!(ink_of("buy fan = \"sunon/mf40101v1\" x 1", "fan"), None);
        assert_eq!(ink_of("install magnet into lid", "magnet"), None);
        assert_eq!(ink_of("param m = 3 mm", "m "), None);
    }

    /// Whether `key` has left the tree. `presented` still answers for what a frame just removed.
    fn gone(rt: &Runtime<AppState>, key: &str) -> bool {
        rt.elements()
            .iter()
            .all(|item| item.exiting || !item.path.contains(key))
    }

    /// Floating controls keep inside the viewport and off each other.
    fn assert_floats_apart(rt: &Runtime<AppState>, keys: &[&str], context: &str) {
        let rect = |key: &str| rt.presented(key).map(|(rect, _)| rect);
        let [vx, vy, vw, vh] = rect("cad_viewport").expect("a viewport");
        for (i, a) in keys.iter().enumerate() {
            let [ax, ay, aw, ah] = rect(a).unwrap_or_else(|| panic!("{a} is up: {context}"));
            assert!(
                ax >= vx + 13.5
                    && ay >= vy + 13.5
                    && ax + aw <= vx + vw - 13.5
                    && ay + ah <= vy + vh - 13.5,
                "{a} leaves the viewport: {context}"
            );
            assert_no_overlap(rt, a, context);
            for b in &keys[i + 1..] {
                let [bx, by, bw, bh] = rect(b).unwrap_or_else(|| panic!("{b} is up: {context}"));
                let across = (ax + aw).min(bx + bw) - ax.max(bx);
                let down = (ay + ah).min(by + bh) - ay.max(by);
                assert!(across <= -5.5 || down <= -5.5, "{a} touches {b}: {context}");
            }
        }
    }

    /// The legend never reaches the axis gizmo the viewport draws in its lower left corner.
    fn assert_legend_clears_gizmo(rt: &Runtime<AppState>, context: &str) {
        let left = |key: &str| rt.presented(key).expect("on screen").0[0];
        let inset = left("mode_legend") - left("cad_viewport");
        assert!(inset >= 80.0, "the legend starts at {inset}: {context}");
    }

    #[test]
    fn a_measurement_is_taken_apart_by_rank() {
        let read = |summary| {
            let (figure, label, specs) = caliper_figures(summary);
            (figure.to_string(), label.to_string(), specs)
        };
        let said = |a: &str, b: &str, c: &str| (a.to_string(), b.to_string(), c.to_string());
        assert_eq!(
            read("Center pitch: 54.000 mm · Ø4.50 / Ø4.50 mm · wall 49.50 mm"),
            said(
                "54.000 mm",
                "Center pitch",
                "Ø4.50 / Ø4.50 mm · wall 49.50 mm"
            )
        );
        assert_eq!(
            read("Parallel distance: 18.000 mm (180.0°)"),
            said("18.000 mm", "Parallel distance", "180.0°")
        );
        assert_eq!(
            read("Plane angle: 90.0° · gap 3.000 mm"),
            said("90.0°", "Plane angle", "gap 3.000 mm")
        );
    }

    #[test]
    fn the_caliper_pill_stands_clear_and_the_footer_stays_quiet() {
        let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
        // The second click of a measurement leaves its face selected.
        state.select_face_by_path("housing.mounts[right]");
        state
            .measure_face_paths("housing.mounts[left]", "housing.mounts[right]")
            .expect("a measurement");
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                for tab in [Tab::View, Tab::TryIt] {
                    state.tab = tab;
                    let rt = window(state, size);
                    let context = format!("{tab:?}, {}, {size:?}", theme.label());
                    let docks: &[&str] = if tab == Tab::View {
                        &["viewport_toolbar", "caliper_pill", "camera_dock"]
                    } else {
                        &["try_actions_dock", "caliper_pill"]
                    };
                    assert_floats_apart(&rt, docks, &context);
                    assert!(rt.presented("selected_face_card").is_none(), "{context}");
                    for words in [
                        "54.000 mm",
                        "Center pitch",
                        "Ø4.50 / Ø4.50 mm · wall 49.50 mm",
                        "Copy",
                    ] {
                        assert!(says(&rt, "caliper_pill", words), "{words}: {context}");
                    }
                    for (shown, _) in ink(&rt, "status_bar") {
                        assert!(
                            !shown.contains("54.0") && !shown.contains("pitch"),
                            "the footer repeats {shown:?}: {context}"
                        );
                    }
                    state = rt.state;
                }
            }
        }

        state.tab = Tab::View;
        let mut rt = window(state, (1280.0, 800.0));
        let at = center(&rt, "btn_caliper_copy");
        drag(&mut rt, at, at);
        assert!(says(&rt, "status_bar", "Copied to clipboard"));
        // The empty part of the control stack belongs to the model.
        let ([x, y, w, h], _) = rt.presented("caliper_pill").expect("the pill");
        let before = camera(&rt);
        let beside = [x + w + 24.0, y + h * 0.5];
        drag(&mut rt, beside, [beside[0] + 40.0, beside[1] + 30.0]);
        assert_ne!(camera(&rt), before, "a drag beside the pill orbits");
        let at = center(&rt, "btn_caliper_clear");
        drag(&mut rt, at, at);
        assert!(gone(&rt, "caliper_pill") && !rt.state.caliper_mode);
    }

    #[test]
    fn the_face_sheet_leaves_the_toolbar_alone() {
        for size in BRACKET_DESKS {
            let rt = desk(0, size, |st| st.select_face_by_path("housing.seat"));
            let docks = ["viewport_toolbar", "selected_face_card", "camera_dock"];
            assert_floats_apart(&rt, &docks, &format!("{size:?}"));
        }
    }

    #[test]
    fn optimize_reads_out_its_result_and_hands_it_to_the_slicer() {
        let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
        state.set_tab(Tab::TryIt);
        state.set_render_mode(RenderMode::TopoDensity);
        let summary = state.topo_summary().expect("a result");
        assert!(summary.starts_with('−') && summary.ends_with("% overhang"));
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("{}, {size:?}", theme.label());
                let docks = ["try_actions_dock", "topo_readout", "mode_legend"];
                assert_floats_apart(&rt, &docks, &context);
                assert_legend_clears_gizmo(&rt, &context);
                assert!(says(&rt, "topo_readout", &summary), "{context}");
                assert!(says(&rt, "topo_readout", "Apply to Build It"), "{context}");
                assert!(!says(&rt, "status_bar", &summary), "{context}");
                assert!(inside(&rt, "try_physics", "try_bench_pane"), "{context}");
                state = rt.state;
            }
        }

        let mut rt = window(state, (1280.0, 800.0));
        let at = center(&rt, "btn_topo_apply");
        drag(&mut rt, at, at);
        assert!(rt.state.tab == Tab::BuildIt && rt.state.topo_applied);
        assert!(rt.state.fea_reinforce_enabled);
        assert!(!rt.state.slice_options.stress_zones.is_empty());
        assert!(says(&rt, "toolpath_legend", "Reinforced"));
        rt.update(|st, _| st.set_tab(Tab::TryIt));
        rt.frame(0.016);
        assert!(says(&rt, "topo_readout", "Open in Build It"));
        let at = center(&rt, "btn_try_optimize");
        drag(&mut rt, at, at);
        assert_eq!(rt.state.render_mode(), RenderMode::Shaded);
        assert!(gone(&rt, "topo_readout"));
    }

    #[test]
    fn toolpath_fea_reads_out_its_seam_and_lights_one_button() {
        let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
        state.set_tab(Tab::TryIt);
        state.run_toolpath_fea();
        let summary = state.toolpath_fea_summary().expect("a result");
        assert!(summary.starts_with("Seam SF "));
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("{}, {size:?}", theme.label());
                let docks = ["try_actions_dock", "toolpath_readout", "mode_legend"];
                assert_floats_apart(&rt, &docks, &context);
                assert_legend_clears_gizmo(&rt, &context);
                assert!(says(&rt, "toolpath_readout", &summary), "{context}");
                assert!(!says(&rt, "status_bar", &summary), "{context}");
                state = rt.state;
            }
        }

        // `Stress` is the bench's own field: pressing it swaps the colours, not the mode.
        let mut rt = window(state, (1280.0, 800.0));
        let at = center(&rt, "btn_try_fea_stress");
        drag(&mut rt, at, at);
        assert_eq!(rt.state.render_mode(), RenderMode::FeaStress);
        assert!(!rt.state.shows_toolpath_fea());
        assert!(gone(&rt, "toolpath_readout"));
        let at = center(&rt, "btn_try_toolpath_fea");
        for lit in [true, false] {
            drag(&mut rt, at, at);
            assert_eq!(rt.state.shows_toolpath_fea(), lit);
        }
        assert_eq!(rt.state.render_mode(), RenderMode::Shaded);
    }

    #[test]
    fn play_and_pause_fit_the_dock_beside_the_cam_angle() {
        let mut state = AppState::new_with_sample(3, ThemePreset::Graphite);
        state.set_tab(Tab::TryIt);
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                for (playing, word) in [(false, "Play"), (true, "Pause")] {
                    state.joint_playing = playing;
                    let rt = window(state, size);
                    let context = format!("{word}, {}, {size:?}", theme.label());
                    assert_floats_apart(&rt, &["try_actions_dock"], &context);
                    assert!(says(&rt, "btn_joint_play", word), "{context}");
                    assert!(says(&rt, "bench_swing", "Cam angle"), "{context}");
                    assert_no_overlap(&rt, "try_bench_pane", &context);
                    state = rt.state;
                }
            }
        }
        state.joint_playing = false;
        let mut rt = window(state, (1280.0, 800.0));
        for playing in [true, false] {
            let at = center(&rt, "btn_joint_play");
            drag(&mut rt, at, at);
            assert_eq!(rt.state.joint_playing, playing);
        }
    }

    #[test]
    fn the_v22_build_controls_are_never_clipped() {
        let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
        state.set_tab(Tab::BuildIt);
        state.toggle_pre_warp();
        state.toggle_mouse_ears();
        assert!(!state.mouse_ear_disks.is_empty());
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("{}, {size:?}", theme.label());
                for pane in ["build_summary_pane", "build_plate_pane"] {
                    assert_no_overlap(&rt, pane, &context);
                }
                for (key, label) in [
                    ("toggle_pre_warp_btn", "Pre-warp"),
                    ("toggle_mouse_ears_btn", "Mouse ears"),
                    ("export_gcode_btn", "Export G-code"),
                    ("export_drawing_pdf_btn", "Drawing PDF"),
                ] {
                    assert!(says(&rt, key, label), "{label}: {context}");
                    assert!(inside(&rt, key, "build_summary_pane"), "{key}: {context}");
                    let ([x, _, w, _], _) = rt.presented(key).expect("on screen");
                    let ([left, _, wide, _], _) =
                        rt.presented("build_summary_pane").expect("summary");
                    assert!(x >= left && x + w <= left + wide - 9.5, "{key}: {context}");
                }
                assert!(says(&rt, "toolpath_legend", "Mouse ear"), "{context}");
                state = rt.state;
            }
        }
    }

    #[test]
    fn mouse_ears_show_on_the_plate_around_the_parts_they_hold() {
        let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
        state.set_tab(Tab::BuildIt);
        let ops = |st: &AppState| format!("{:?}", plate_shape(st, 512.0, &st.palette)).len();
        let bare = ops(&state);
        state.toggle_mouse_ears();
        assert!(ops(&state) > bare, "the switch draws its discs at once");
        let plate = state.plate_layout.as_ref().expect("a plate");
        for ear in &state.mouse_ear_disks {
            let [x, y] = ear.center_xy;
            let held = plate.placements.iter().any(|placed| {
                let [x0, y0, x1, y1] = placed.bounds_xy;
                (x0 - 1.0..=x1 + 1.0).contains(&x) && (y0 - 1.0..=y1 + 1.0).contains(&y)
            });
            assert!(held, "an ear at {x:.1}, {y:.1} holds nothing");
        }
        state.toggle_mouse_ears();
        assert_eq!(ops(&state), bare);
    }

    /// The rover, once for every theme and window size, on the tab under test.
    fn every_desk(mut state: AppState, look: impl Fn(&Runtime<AppState>, (f32, f32), &str)) {
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                look(&rt, size, &format!("{}, {size:?}", theme.label()));
                state = rt.state;
            }
        }
    }

    #[test]
    fn a_pattern_is_named_by_its_stem() {
        for (name, stem) in [
            ("fin_0", Some("fin")),
            ("fin_11", Some("fin")),
            ("spacer_0_1", Some("spacer")),
            ("stage.planet_2", Some("stage.planet")),
            ("cover_rim", None),
            ("pcb_u1", None),
            ("_3", None),
            ("fin_", None),
        ] {
            assert_eq!(pattern_stem(name), stem, "{name}");
        }
    }

    #[test]
    fn the_rover_lists_patterns_and_boards_as_one_row() {
        let state = AppState::new_with_sample(ROVER, ThemePreset::Graphite);
        let rows = part_rows(&state);
        let mut listed: Vec<usize> = rows.iter().flatten().copied().collect();
        listed.sort_unstable();
        let all: Vec<usize> = (0..state.mesh.parts.len()).collect();
        assert_eq!(listed, all, "every part is in exactly one row");

        let names: Vec<String> = rows.iter().map(|row| part_row_name(&state, row)).collect();
        let named = |name: &str| {
            let at = names.iter().position(|n| n == name);
            rows[at.unwrap_or_else(|| panic!("{name} has a row"))].clone()
        };
        for (name, count) in [
            ("fin", 12),
            ("spacer", 4),
            ("pillar", 4),
            ("stage.planet", 3),
            ("cnc_housing", 1),
        ] {
            assert_eq!(named(name).len(), count, "{name}");
        }
        let (fins, board) = (named("fin"), named("pcb"));
        let on_board = state.mesh.parts.iter().filter(|p| p.name.starts_with("pcb"));
        assert_eq!(board.len(), on_board.count());

        every_desk(state, |rt, size, context| {
            assert_no_overlap(rt, "sidebar_scroll", context);
            let words = |row: &[usize]| -> Vec<String> {
                let shown = ink(rt, &format!("part_row_{}", row[0]));
                shown.into_iter().map(|(word, _)| word).collect()
            };
            assert_eq!(words(&fins)[..3], ["fin", "×12", "CNC"], "{context}");
            let mass: f32 = fins.iter().map(|&i| rt.state.mesh.parts[i].mass_g).sum();
            assert_eq!(words(&fins)[3], format!("{mass:.1} g"), "{context}");
            for (name, kind) in [
                ("cnc_housing", "CNC"),
                ("tpms_cover", "TPMS"),
                ("pcb", "PCB"),
                ("power_bus", "Wire"),
                ("can_bus", "Wire"),
                ("stepper", "Std"),
                ("rail", "Std"),
            ] {
                let row = named(name);
                let said = words(&row);
                assert!(said[0] == name && said.iter().any(|w| w == kind), "{said:?}");
                if size.1 >= 720.0 {
                    let key = format!("part_row_{}", row[0]);
                    assert!(inside(rt, &key, "sidebar_scroll"), "{name}: {context}");
                }
            }
            if size.1 >= 800.0 {
                for idx in 0..3 {
                    let key = format!("check_row_{idx}");
                    assert!(inside(rt, &key, "sidebar_scroll"), "{key}: {context}");
                }
            }
        });
    }

    #[test]
    fn one_press_hides_a_whole_pattern() {
        let state = AppState::new_with_sample(ROVER, ThemePreset::Graphite);
        let mut rt = window(state, (1280.0, 800.0));
        let rows = part_rows(&rt.state);
        let fins = rows.iter().find(|r| r.len() == 12 && rt.state.mesh.parts[r[0]].name == "fin_0");
        let fins = fins.expect("the fins share a row");
        for hidden in [true, false] {
            let at = center(&rt, &format!("part_row_{}", fins[0]));
            drag(&mut rt, at, at);
            for idx in 0..rt.state.mesh.parts.len() {
                assert_eq!(rt.state.is_part_hidden(idx), hidden && fins.contains(&idx));
            }
        }
    }

    #[test]
    fn the_stock_simulation_keeps_its_controls_apart_and_its_pins_away() {
        for sample in [4, ROVER] {
            let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
            state.set_tab(Tab::View);
            let rt = window(state, (1280.0, 800.0));
            let pinned = |rt: &Runtime<AppState>| !gone(rt, "vp_pin_");
            assert!(pinned(&rt), "sample {sample} has pins to hide");
            let mut state = rt.state;
            state.enter_cam_stock_preview(Some(0.85));
            every_desk(state, |rt, _, context| {
                let docks = ["viewport_toolbar", "cam_sim_pill", "mode_legend", "camera_dock"];
                assert_floats_apart(rt, &docks, context);
                assert_legend_clears_gizmo(rt, context);
                assert!(says(rt, "cam_sim_pill", "85%"), "{context}");
                for word in ["Billet", "Machined", "Rest", "Gouge"] {
                    assert!(says(rt, "mode_legend", word), "{word}: {context}");
                }
                assert!(!pinned(rt), "a pin floats over the billet: {context}");
            });
        }
    }

    #[test]
    fn small_print_over_the_model_stays_readable() {
        // What the stock simulation and the bearing block put behind these sheets.
        let behind = [
            Color::srgb_u8(245, 156, 43),
            Color::srgb_u8(41, 214, 235),
            Color::srgb_u8(191, 212, 222),
            Color::srgb_u8(224, 112, 58),
            Color::srgb_u8(20, 20, 22),
        ];
        for theme in THEMES {
            let p = theme.resolve();
            for ground in behind {
                let sheet = blend(ground, p.panel, SOLID_ALPHA);
                for (what, ink) in [("text", p.text), ("muted text", p.text_muted)] {
                    let ratio = crate::theme::contrast_ratio(ink, sheet);
                    assert!(ratio >= 4.5, "{}: {what} is {ratio:.2}:1", theme.label());
                }
            }
        }
    }

    #[test]
    fn the_solve_card_shows_every_name_and_the_footer_stays_quiet() {
        let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
        state.set_tab(Tab::TryIt);
        state.run_autonomous_solve();
        let summary = state.solve_summary().expect("a result");
        assert_eq!(state.status_toast.as_ref(), Some(&summary));
        every_desk(state, |rt, _, context| {
            // `ink` fails on any text that is cut.
            assert_floats_apart(rt, &["try_actions_dock", "solve_pareto_card"], context);
            let ([_, _, w, h], _) = rt.presented("solve_pareto_card").expect("the card");
            assert!(w <= 265.5 && h <= 215.0, "{w} × {h}: {context}");
            for spec in &rt.state.doc.params {
                assert!(says(rt, "solve_params", &spec.name), "{}: {context}", spec.name);
            }
            for words in ["Min SF", "Mass (g)"] {
                assert!(says(rt, "solve_plot", words), "{words}: {context}");
            }
            for (shown, _) in ink(rt, "status_bar") {
                assert!(!shown.contains("Converged"), "{shown:?}: {context}");
            }
        });

        // Elsewhere the footer is the only place that says it.
        let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
        state.run_autonomous_solve();
        let mut rt = window(state, (1280.0, 800.0));
        assert!(says(&rt, "status_bar", &summary));
        rt.update(|st, _| st.set_tab(Tab::TryIt));
        rt.frame(0.016);
        let at = center(&rt, "btn_solve_dismiss");
        drag(&mut rt, at, at);
        assert!(rt.state.solve_report.is_none() && gone(&rt, "solve_pareto_card"));
    }

    #[test]
    fn a_long_model_keeps_its_solve_card_short() {
        let state = AppState::new_with_sample(0, ThemePreset::Graphite);
        let mut rep = multiphysics::run_parametric_solve(&state.doc, state.solve_objective, 4)
            .expect("a report");
        rep.best_param_map = (0..11).map(|i| (format!("rib_fillet_start_{i}"), 1.5)).collect();
        rep.initial.params = vec![1.5; 11];
        rep.initial.params[9] = 2.0;
        let mut state = state;
        state.solve_report = Some(rep);
        state.set_tab(Tab::TryIt);
        let rt = window(state, (960.0, 640.0));
        let shown = ink(&rt, "solve_params");
        assert_eq!(shown[0].0, "rib_fillet_start_9", "what moved comes first");
        assert!(shown.iter().any(|(word, _)| word == "+5 more"));
        assert_floats_apart(&rt, &["try_actions_dock", "solve_pareto_card"], "eleven");
    }

    #[test]
    fn chatter_is_a_warning_with_a_way_out() {
        let state = AppState::new_with_sample(4, ThemePreset::Graphite);
        let bundle = multiphysics::run_cam_suite(&state.doc, &state.mesh, None);
        let mut phys = bundle.milling_physics;
        let mut read = |margin: f32, rpm: u32, code: Option<&str>| {
            phys.chatter_margin = margin;
            phys.recommended_rpm = rpm;
            phys.critical_ap_lim_mm = 0.3759;
            phys.diagnostic = code.map(str::to_string);
            chatter_words(&phys)
        };
        let warn = |words: &str| (Severity::Warn, words.to_string());
        let code = Some("#CHATTER!");
        assert_eq!(read(0.125, 18_000, code), warn("#CHATTER! 0.1× · try 18k RPM"));
        assert_eq!(read(0.97, 17_950, code), warn("#CHATTER! 0.9× · try 17950 RPM"));
        // The solver found no stable speed, so none is made up.
        assert_eq!(read(0.125, 0, code), warn("#CHATTER! 0.1× · cut ≤ 0.37 mm"));
        assert_eq!(read(0.0, 0, Some("#APPROX!")), warn("#APPROX! chatter unknown"));
        assert_eq!(read(1.0, 12_000, None), (Severity::Pass, "Stable 1.0×".to_string()));
    }

    #[test]
    fn the_rover_build_summary_is_never_clipped() {
        let mut state = AppState::new_with_sample(ROVER, ThemePreset::Graphite);
        state.set_tab(Tab::BuildIt);
        every_desk(state, |rt, size, context| {
            assert_no_overlap(rt, "build_summary_pane", context);
            let ([x, _, w, _], _) = rt.presented("build_summary_pane").expect("summary");
            for (word, [at, _, wide, _]) in ink(rt, "build_summary_pane") {
                assert!(
                    at >= x && at + wide <= x + w - 17.5,
                    "{word:?} leaves its column: {context}"
                );
            }
            for card in ["build_cam_section", "build_harness_section"] {
                let ([x, _, w, _], _) = rt.presented(card).expect(card);
                for (word, [at, _, wide, _]) in ink(rt, card) {
                    assert!(
                        at >= x + 10.5 && at + wide <= x + w - 10.5,
                        "{word:?} leaves {card}: {context}"
                    );
                }
                if size.1 >= 800.0 {
                    assert!(inside(rt, card, "build_summary_pane"), "{card}: {context}");
                }
            }
            let badge = ink(rt, "cam_chatter_badge");
            assert!(badge[0].0.starts_with("#CHATTER! 0.1×"), "{badge:?}");
            for words in ["Export CNC .nc", "Preview Stock 3D"] {
                assert!(says(rt, "build_cam_section", words), "{words}: {context}");
            }
            for wire in ["power_bus (16 AWG)", "can_bus (22 AWG)"] {
                assert!(says(rt, "build_harness_section", wire), "{wire}: {context}");
            }
        });
    }
}
