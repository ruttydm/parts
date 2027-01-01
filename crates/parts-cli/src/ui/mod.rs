//! The review desk: a dark shell framing a lit viewport, and three quiet benches beside it.
//!
//! House rules, so the surface stays calm:
//! - regions separate by tone; a hairline appears only where two regions really meet;
//! - agents edit the file and people review it. A slider only previews a value, and the first
//!   thing offered for a preview is `Copy edit`, which hands it to the agent;
//! - what a model does not have is not shown: no thermal overlay without a heat source, no DXF
//!   without sheet metal;
//! - neutral ink does the work. `accent` marks previewed values and `Copy edit`, and
//!   `pass`/`warn`/`fail` appear only for real proof results;
//! - sans for everything a person reads, mono with tabular figures for everything they measure
//!   or paste: dimensions, face paths, source and `#CODE!` diagnostics;
//! - measurements are never cut off with an ellipsis: they shorten to their leading quantity or
//!   wrap.

mod audit;
mod build_it;
mod chrome;
mod code;
mod continuum;
mod controls;
mod factory;
mod frontier;
mod hand;
mod lifecycle;
mod overlays;
mod plate;
mod sidebar;
mod solve;
#[cfg(test)]
mod tests;
mod try_it;
mod viewport;
mod words;

use crate::state::{AppState, Tab};
use crate::theme::Palette;
use build_it::build_it_tab;
use chrome::{MODEL_SWITCHER, model_menu, status_bar, top_bar};
use code::code_tab;
use controls::{Glyph, glyph, menu_backdrop, open_editor_button};
use parts_view::{RenderMode, ViewPreset};
use rune::{Cursor, Cx, El, Key, KeyEvent, Span, TextStyle, Tx, col, el, row, text};
use sidebar::sidebar;
use try_it::try_it_tab;
use viewport::{LENS_BUTTON, lens_menu, view_tab};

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
const BENCH_H: f32 = 548.0;
/// What the power line adds to it, for a model with a circuit.
const POWER_LINE_H: f32 = 21.0;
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
    fn audit_h(self, bench_h: f32) -> f32 {
        let h = self.content_h();
        let most = h * if self.compact { 0.40 } else { 0.46 };
        // A power line takes its room from the audit, even where that is at its shortest.
        let least = h * 0.25 - (bench_h - BENCH_H);
        (h - bench_h).clamp(least, most)
    }

    fn bench_w(self) -> f32 {
        if self.compact { 320.0 } else { 384.0 }
    }

    /// The Try It bench closes up before it scrolls: first its gaps, then its secondary words.
    fn bench_gap(self) -> f32 {
        match self.content_h() {
            h if h >= 700.0 => 13.0,
            h if h >= 600.0 => 8.0,
            _ => 6.0,
        }
    }

    fn bench_pad(self) -> f32 {
        match self.content_h() {
            h if h >= 700.0 => 16.0,
            h if h >= 600.0 => 12.0,
            _ => 10.0,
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
            if s.close_menus() {
                return true;
            }
            if s.caliper_mode || s.caliper_measurement.is_some() {
                s.clear_caliper();
                s.caliper_mode = false;
                return true;
            }
            if s.selected_face.is_some() {
                s.select_face(None);
                return true;
            }
            // Gives the pinch back to orbiting.
            s.hand_enabled && s.hand_focused_param.take().is_some()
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
            "h" | "H" => {
                s.toggle_hand_control();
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

    let root = col()
        .key("parts_root")
        .w_full()
        .h_full()
        .fill(p.sidebar)
        .child(top_bar(s, p, frame))
        .child(
            row()
                .grow(1.0)
                .min_h(0.0)
                .min_w(0.0)
                .child(sidebar(s, p, frame))
                .child(content),
        )
        .child(status_bar(s, p, frame));
    match open_menu(s, p, frame) {
        Some((anchor, menu)) => root.child(menu_backdrop(anchor, width, height)).child(menu),
        None => root,
    }
}

/// The dropdown that is open, with the key of the control it hangs from.
fn open_menu(s: &AppState, p: &Palette, frame: Frame) -> Option<(&'static str, El)> {
    if s.model_menu_open {
        Some((MODEL_SWITCHER, model_menu(s, p, frame)))
    } else if s.lens_menu_open && s.tab == Tab::View {
        Some((LENS_BUTTON, lens_menu(s, p, frame)))
    } else {
        None
    }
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
