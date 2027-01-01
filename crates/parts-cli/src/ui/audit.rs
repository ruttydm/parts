//! The proof audit under the test bench: every check, what it measured, and its limit.

use super::continuum::continuum_row_h;
use super::controls::{
    empty_note, face_path, list_row, pane_header, severity_color, severity_glyph,
};
use super::frontier::{battery_line, life_line};
use super::lifecycle::feel_row_h;
use super::try_it::{power_reading, top_lever};
use super::words::{Reading, capitalised, check_label, face_title, typographic};
use super::{
    BENCH_H, BODY, Frame, META, MONO_ADVANCE, MONO_SMALL, POWER_LINE_H, SANS_ADVANCE, TITLE,
};
use crate::state::AppState;
use crate::theme::Palette;
use parts_proof::{CheckItem, Severity};
use rune::{El, ScrollSpec, col, el, row, text};

pub(super) fn proof_audit(s: &AppState, p: &Palette, frame: Frame) -> El {
    const LIMIT_W: f32 = 156.0;
    const EVIDENCE_W: f32 = 64.0;
    const CODE_W: f32 = 74.0;
    let wide = !frame.compact;
    // The bench above only grows for a model that has these to report.
    let extra_lines = usize::from(power_reading(s).is_some())
        + usize::from(battery_line(s).is_some())
        + usize::from(life_line(s).is_some());
    let extra =
        extra_lines as f32 * POWER_LINE_H + feel_row_h(s, frame) + continuum_row_h(s, frame);
    // Without a lever to pull, its row is free for one of them.
    let extra = if top_lever(s, p, frame).is_none() {
        (extra - POWER_LINE_H).max(0.0)
    } else {
        extra
    };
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
    let widest_face = if frame.content_w() >= 1000.0 {
        216.0
    } else {
        176.0
    };
    let face_w =
        (longest_face as f32 * MONO_SMALL.size * MONO_ADVANCE + 4.0).clamp(116.0, widest_face);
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
        .max_h(frame.audit_h(BENCH_H + extra))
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
pub(super) fn limit_cell(limit: &str, p: &Palette) -> El {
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
