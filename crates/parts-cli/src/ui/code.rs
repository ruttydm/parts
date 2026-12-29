//! The Code tab: the source with a proof result beside each `must`, the changes to it, and the named
//! faces it can refer to.

use super::controls::{
    empty_note, face_path, ghost_button, list_row, open_editor_button, pane_header, pill_button,
    segmented,
};
use super::try_it::sim_severity;
use super::try_it::sim_target;
use super::words::{leading_quantity, surface_name, thousands, typographic};
use super::{
    CODE, CODE_LINE_H, DIFF_TEXT_X, Frame, META, META_NUM, META_STRONG, MONO_ADVANCE, MONO_SMALL,
    TITLE,
};
use crate::state::{AppState, CodeDiffBase, CodeDiffLine, DiffLineKind, PhysicsRule, Tab};
use crate::theme::{Palette, blend};
use parts_proof::{CheckItem, DiagnosticCode, Severity};
use rune::{Align, Color, El, ScrollSpec, Span, SpanBox, TextStyle, Tx, col, el, row, text};
use std::ops::Range;

pub(super) fn code_tab(s: &AppState, p: &Palette, frame: Frame) -> El {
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

    let tally = s.code_show_diff.then(|| {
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
    });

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
            col()
                .gap(2.0)
                .min_w(0.0)
                .shrink()
                .child(
                    row()
                        .gap(8.0)
                        .min_w(0.0)
                        .items_baseline()
                        .child(
                            text(s.display_filename())
                                .font(TITLE)
                                .color(p.text)
                                .truncate()
                                .shrink(),
                        )
                        .children(tally),
                )
                .child(
                    text("Read-only · edited by your agent")
                        .key("code_read_only")
                        .font(META)
                        .color(p.text_muted),
                ),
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
pub(super) fn edited_range(old: &str, new: &str) -> Option<(Range<usize>, Range<usize>)> {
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
pub(super) fn reveal_code_line(s: &mut AppState, tx: &mut Tx, glide: bool) {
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

pub(super) fn reveal_face_row(s: &mut AppState, tx: &mut Tx, glide: bool) {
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
            col()
                .gap(2.0)
                .child(text("Named faces").font(TITLE).color(p.text))
                .child(
                    text(format!("{} in this model", s.mesh.faces.len()))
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

pub(super) struct MustResult {
    /// `None` when no check covers the rule: unknown never reads as a pass.
    pub(super) severity: Option<Severity>,
    pub(super) evidence: String,
}

/// Finds the proof result that answers one `must` line, with the number behind it.
pub(super) fn must_result(line: &str, s: &AppState) -> MustResult {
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
        let target = parse_safety_factor(line).unwrap_or(sim_target(s));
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
pub(super) fn tokenize_parts_line(line: &str, p: &Palette) -> Vec<Span> {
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

/// Safety factor the model itself asks for (`must hold … safety_factor: X`).
pub(super) fn parse_safety_factor(line: &str) -> Option<f32> {
    let rest = line.split("safety_factor").nth(1)?;
    let number: String = rest
        .trim_start_matches([':', '=', '>', ' '])
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    number.parse().ok().filter(|v: &f32| *v > 0.0)
}
