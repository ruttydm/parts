//! Buttons, switches, sliders, floating sheets and line icons. The only place chrome is drawn.

use super::{META, META_NUM, META_STRONG, MONO, MONO_SMALL, NOTE, SECTION};
use crate::state::AppState;
use crate::theme::Palette;
use parts_proof::Severity;
use rune::{
    Align, Color, Cursor, Drag, El, LineCap, LineJoin, Shape, Side, Span, StrokeStyle, TextStyle,
    Tx, WheelEvent, canvas, canvas_with, col, el, row, text,
};

/// Decimals that show every step of a parameter exactly: a 0.25 step never reads as 0.3.
pub(super) fn step_decimals(step: f32) -> usize {
    let whole = |v: f32| (v - v.round()).abs() < 1e-3;
    if whole(step) {
        0
    } else if whole(step * 10.0) {
        1
    } else {
        2
    }
}

/// Width of a short run of UI text, before layout. Closer than [`SANS_ADVANCE`] for single words.
pub(super) fn sans_width(shown: &str, size: f32) -> f32 {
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

/// A face path with its part name receding, so the eye lands on the face itself.
pub(super) fn face_path(path: &str, p: &Palette) -> El {
    let split = path.find('.').map_or(0, |dot| dot + 1);
    text(path)
        .font(MONO_SMALL)
        .color(p.text)
        .spans(vec![Span::new(0, split).color(p.text_dim)])
        .truncate_middle()
}

pub(super) fn stat(label: &'static str, value: El, p: &Palette) -> El {
    col()
        .gap(3.0)
        .child(text(label).font(META).color(p.text_dim))
        .child(value)
}

/// A number with its unit set smaller and quieter on the same baseline.
pub(super) fn measure(value: &str, unit: &str, font: TextStyle, p: &Palette) -> El {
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

pub(super) fn quiet_button(key: impl Into<String>, p: &Palette) -> El {
    quiet(row().key(key.into()).items_center(), p)
}

/// Clickable area with no resting chrome.
pub(super) fn quiet(content: El, p: &Palette) -> El {
    content
        .radius(p.rounded(1.0))
        .continuous_corners()
        .hover(p.text.alpha(0.06))
        .press(p.text.alpha(0.10))
}

/// Header action: a hairline outline, so it reads as a button beside plain text at rest.
pub(super) fn ghost_button(key: impl Into<String>, p: &Palette) -> El {
    quiet_button(key, p)
        .h(25.0)
        .px(9.0)
        .gap(6.0)
        .border(1.0, p.border_strong)
}

pub(super) fn open_editor_button(key: &'static str, labelled: bool, p: &Palette) -> El {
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
pub(super) fn segmented(key: &'static str, p: &Palette) -> El {
    row()
        .key(key)
        .gap(2.0)
        .padding(2.0)
        .radius(p.rounded(1.25))
        .continuous_corners()
        .fill(p.surface)
}

/// Secondary action: a quiet tonal button.
pub(super) fn soft_button(key: impl Into<String>, p: &Palette) -> El {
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
pub(super) fn switch(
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
pub(super) fn pill_button(key: impl Into<String>, active: bool, p: &Palette) -> El {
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
pub(super) fn choice(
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

pub(super) fn hud_button(key: &'static str, active: bool, p: &Palette) -> El {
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
pub(super) fn floating(content: El, p: &Palette) -> El {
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
pub(super) fn floating_solid(content: El, p: &Palette) -> El {
    floating(content, p).fill(p.panel.alpha(SOLID_ALPHA))
}

pub(super) const SOLID_ALPHA: f32 = 0.96;

pub(super) fn hud(p: &Palette) -> El {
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

/// A dropdown under the control keyed `anchor`. It belongs at the root, above [`menu_backdrop`].
pub(super) fn menu(key: &'static str, anchor: &'static str, width: f32, p: &Palette) -> El {
    floating_solid(
        col()
            .key(key)
            .w(width)
            .padding(5.0)
            .gap(1.0)
            .radius(p.rounded(1.6)),
        p,
    )
    .anchored(anchor, Side::Bottom, Align::Start, 6.0)
}

/// Covers the window behind an open dropdown, so the next press anywhere only closes it.
pub(super) fn menu_backdrop(anchor: &'static str, width: f32, height: f32) -> El {
    el().key("menu_backdrop")
        .w(width)
        .h(height)
        .anchored_backdrop(anchor)
        .cursor(Cursor::Default)
        .label("Close menu")
        .on_press(|st: &mut AppState| {
            st.close_menus();
        })
        .on_wheel(|_: &mut AppState, _: WheelEvent, _: &mut Tx| true)
}

/// The line between two groups in one bar.
pub(super) fn divider(p: &Palette) -> El {
    el().w(1.0).h(14.0).fill(p.border_strong)
}

pub(super) fn nudge(
    key: String,
    icon: Glyph,
    p: &Palette,
    action: impl Fn(&mut AppState) + 'static,
) -> El {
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

pub(super) struct SliderLook {
    pub(super) frac: f32,
    /// Where the value started, marked on the track once it has moved.
    pub(super) origin: Option<f32>,
    pub(super) fill: Color,
}

/// A 3 pt track with a round thumb and a full-height hit area.
pub(super) fn slider(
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
pub(super) fn list_row(key: String, active: bool, p: &Palette) -> El {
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

/// The head of a pane in the Code tab: a title with a line under it, and what can be done.
pub(super) fn pane_header(title: El, trailing: El) -> El {
    row()
        .w_full()
        .h(56.0)
        .px(20.0)
        .items_center()
        .justify_between()
        .child(title)
        .child(trailing)
}

pub(super) fn section_text(title: &str, p: &Palette) -> El {
    text(title.to_uppercase()).font(SECTION).color(p.text_dim)
}

pub(super) fn section_label(title: &str, trailing: Option<String>, p: &Palette) -> El {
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

pub(super) fn empty_note(message: &str, p: &Palette) -> El {
    text(message)
        .font(NOTE)
        .color(p.text_dim)
        .wrap()
        .w_full()
        .px(8.0)
        .py(4.0)
}

pub(super) fn hairline(p: &Palette) -> El {
    el().w_full().h(1.0).fill(p.border)
}

pub(super) fn fact(label: &'static str, value: El, p: &Palette) -> El {
    row()
        .w_full()
        .items_center()
        .justify_between()
        .gap(12.0)
        .child(text(label).font(META).color(p.text_dim))
        .child(value)
}

pub(super) fn quantity(value: String, ink: Color) -> El {
    text(value).font(MONO).color(ink)
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Glyph {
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
    Hand,
    Play,
    Pause,
    Copy,
    ChevronDown,
    ChevronUp,
}

/// Line icons on a 16-unit grid, drawn as vectors so they stay crisp at any scale factor.
pub(super) fn glyph(icon: Glyph, size: f32, ink: Color) -> El {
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
        Glyph::Hand => {
            // Four fingers, and one line from the thumb around the palm to the little finger.
            shape = stroke(
                shape,
                &[
                    [2.6, 8.4],
                    [5.6, 12.2],
                    [7.2, 14.0],
                    [10.8, 14.0],
                    [12.9, 11.4],
                    [12.9, 5.6],
                ],
                false,
                1.3,
            );
            for (x, top, foot) in [(5.5, 3.8, 9.6), (8.0, 2.0, 8.0), (10.5, 3.0, 8.0)] {
                shape = shape.line([x, top], [x, foot], 1.3, LineCap::Round, ink);
            }
        }
        Glyph::Copy => {
            // Two sheets, the front one whole and the back one peeking out behind it.
            shape = stroke(
                shape,
                &[[6.0, 6.0], [13.2, 6.0], [13.2, 13.2], [6.0, 13.2]],
                true,
                1.3,
            );
            shape = stroke(
                shape,
                &[
                    [3.6, 10.0],
                    [2.8, 10.0],
                    [2.8, 2.8],
                    [10.0, 2.8],
                    [10.0, 3.6],
                ],
                false,
                1.3,
            );
        }
        Glyph::ChevronDown => {
            shape = stroke(shape, &[[4.2, 6.4], [8.0, 10.2], [11.8, 6.4]], false, 1.5);
        }
        Glyph::ChevronUp => {
            shape = stroke(shape, &[[4.2, 9.8], [8.0, 6.0], [11.8, 9.8]], false, 1.5);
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
pub(super) fn severity_glyph(severity: Severity, size: f32, p: &Palette) -> El {
    let (icon, label) = match severity {
        Severity::Pass => (Glyph::Check, "Pass"),
        Severity::Warn => (Glyph::Warn, "Warning"),
        Severity::Fail => (Glyph::Fail, "Fail"),
    };
    glyph(icon, size, severity_color(severity, p)).label(label)
}

pub(super) fn severity_color(severity: Severity, p: &Palette) -> Color {
    match severity {
        Severity::Pass => p.pass,
        Severity::Warn => p.warn,
        Severity::Fail => p.fail,
    }
}

pub(super) fn rgb_f32_to_color([r, g, b]: [f32; 3]) -> Color {
    let byte = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
    Color::srgb_u8(byte(r), byte(g), byte(b))
}
