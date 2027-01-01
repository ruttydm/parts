//! The review sidebar: what the model is made of, what was checked, and what a person noted.

use super::audit::limit_cell;
use super::controls::{
    Glyph, empty_note, glyph, list_row, quiet_button, rgb_f32_to_color, section_label,
    section_text, severity_color, severity_glyph,
};
use super::words::{
    capitalised, check_label, failing_measure, fit_measure, pretty_date, selected_face,
};
use super::{
    BODY, Frame, LABEL, META, META_NUM, META_STRONG, MONO, MONO_ADVANCE, MONO_SMALL, NOTE,
    SANS_ADVANCE,
};
use crate::state::{AppState, Tab};
use crate::theme::Palette;
use parts_geom::{PartInstance, PartKind};
use parts_lang::{PartDoc, UseTarget};
use parts_proof::{CheckItem, Severity};
use rune::{Align, El, ScrollSpec, TextStyle, col, el, row, text};
use std::collections::HashMap;

pub(super) fn sidebar(s: &AppState, p: &Palette, frame: Frame) -> El {
    let body = col()
        .key("sidebar_scroll")
        .grow(1.0)
        .min_h(0.0)
        .w_full()
        .scroll(ScrollSpec::default())
        .scroll_edge_fade(18.0)
        .px(8.0)
        .pt(6.0)
        .pb(12.0)
        .gap(14.0)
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

/// A parts list longer than this shows only its first rows, so the checks and pins under it stay
/// in view. The last row opens the rest.
const PARTS_SHOWN: usize = 5;

fn parts_section(s: &AppState, p: &Palette, frame: Frame) -> El {
    let mut sec = col().gap(1.0).child(
        section_label("Parts", Some(format!("{:.1} g", s.mesh.total_mass_g)), p)
            .help("Solid mass, before infill"),
    );
    if s.mesh.parts.is_empty() {
        return sec.child(empty_note("No solid loaded", p));
    }
    let mut rows = part_rows(s);
    let total = rows.len();
    // One or two rows more are not worth a fold.
    let long = total > PARTS_SHOWN + 2;
    if long && !s.parts_expanded {
        rows.truncate(PARTS_SHOWN);
    }
    let folded = total - rows.len();
    let mass_of = |row: &Vec<usize>| -> f32 { row.iter().map(|&i| s.mesh.parts[i].mass_g).sum() };
    // A kilogram takes more digits than a screw, and every row keeps the same column.
    let mass_w = rows
        .iter()
        .map(|row| format!("{:.1} g", mass_of(row)).len() as f32)
        .fold(0.0, |most, digits| digits.max(most))
        * MONO_SMALL.size
        * MONO_ADVANCE;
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
        let mass = mass_of(&members);
        let verb = if hidden { "Show" } else { "Hide" };

        let full = part_row_name(s, &members);
        // A narrow sidebar leaves out which subassembly a part came with; the tooltip has it.
        let shown = match full.rsplit_once('.') {
            Some((_, leaf)) if frame.compact => leaf.to_string(),
            _ => full.clone(),
        };
        let mut name = row()
            .grow(1.0)
            .min_w(0.0)
            .gap(6.0)
            .items_baseline()
            .child(text(shown).font(BODY).color(ink).truncate_middle().shrink());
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
                .h(24.0)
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
                                .w(mass_w.max(46.0))
                                .align(Align::End)
                                .font(MONO_SMALL)
                                .color(p.text_muted),
                        ),
                )
                .on_press(move |st: &mut AppState| st.toggle_parts_visibility(&members)),
        );
    }
    if long {
        let (words, icon) = if folded > 0 {
            (format!("{folded} more"), Glyph::ChevronDown)
        } else {
            ("Show fewer".to_string(), Glyph::ChevronUp)
        };
        sec = sec.child(
            list_row("parts_fold".to_string(), false, p)
                .h(24.0)
                .on_press(|st: &mut AppState| st.parts_expanded = !st.parts_expanded)
                .child(el().w(8.0).center().child(glyph(icon, 10.0, p.text_dim)))
                .child(text(words).font(META).color(p.text_muted)),
        );
    }
    sec
}

/// How a part comes to exist, in the word the lists use for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Process {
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
    pub(super) fn of_part(part: &PartInstance) -> Self {
        let lower_name = part.name.to_ascii_lowercase();
        if lower_name.starts_with("wire_") {
            return Self::Wire;
        }
        if lower_name.contains("tpms")
            || lower_name.contains("gyroid")
            || lower_name.contains("lattice")
        {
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

    pub(super) fn of_part_in_doc(part: &PartInstance, doc: &PartDoc) -> Self {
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
    pub(super) fn of_made(material: &str, names: &[&str]) -> Self {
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

    pub(super) fn label(self) -> &'static str {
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
pub(super) fn part_rows(s: &AppState) -> Vec<Vec<usize>> {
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
    let mut rows = gather_twins(s, rows);
    // A copy that `place` sets down belongs to a part declared elsewhere. The parts themselves
    // come first, so a folded list opens with the product and not with its trim.
    rows.sort_by_key(|row| {
        let part = &s.mesh.parts[row[0]];
        matches!(part.kind, PartKind::Printed) && !s.doc.face_source_lines.contains_key(&part.name)
    });
    rows
}

/// Parts of one shape that are named for where they sit, such as `cap_screw_sw` and `cap_screw_ne`,
/// share the row of the first. Two may be a left and a right that matter apart, so it takes three.
fn gather_twins(s: &AppState, rows: Vec<Vec<usize>>) -> Vec<Vec<usize>> {
    const SAME_MASS: f32 = 0.005;
    let parts = &s.mesh.parts;
    let made = |row: &Vec<usize>| row.len() == 1 && matches!(parts[row[0]].kind, PartKind::Printed);
    // Every way to drop one word of a name leads to the rows it could join.
    let mut by_rest: HashMap<(usize, String), Vec<usize>> = HashMap::new();
    for (at, row) in rows.iter().enumerate().filter(|(_, row)| made(row)) {
        let words = parts[row[0]].name.split('_').count();
        for word in (0..words).filter(|_| words > 1) {
            let rest = without_word(&parts[row[0]].name, word);
            by_rest.entry((word, rest)).or_default().push(at);
        }
    }
    let mut groups: Vec<Vec<usize>> = by_rest
        .into_values()
        .map(|group| {
            let first = &parts[rows[group[0]][0]];
            let process = Process::of_part_in_doc(first, &s.doc);
            let same = |at: &usize| {
                let part = &parts[rows[*at][0]];
                part.material == first.material
                    && Process::of_part_in_doc(part, &s.doc) == process
                    && (part.mass_g - first.mass_g).abs() <= first.mass_g.abs() * SAME_MASS
            };
            group.into_iter().filter(same).collect::<Vec<_>>()
        })
        .filter(|group| group.len() >= 3)
        .collect();
    // The larger family wins a part that two could claim; the model's order settles the rest.
    groups.sort_by_key(|group| (std::cmp::Reverse(group.len()), group[0]));
    let mut joins: Vec<Option<usize>> = vec![None; rows.len()];
    for group in groups {
        if group.iter().all(|&at| joins[at].is_none()) {
            for &at in &group {
                joins[at] = Some(group[0]);
            }
        }
    }
    let mut merged = rows.clone();
    for (at, row) in rows.iter().enumerate() {
        if let Some(head) = joins[at].filter(|&head| head != at) {
            merged[head].extend(row);
            merged[at].clear();
        }
    }
    merged.retain(|row| !row.is_empty());
    merged
}

/// `chassis_cap_screw_sw` without its fourth word.
fn without_word(name: &str, word: usize) -> String {
    let kept = name.split('_').enumerate().filter(|(at, _)| *at != word);
    kept.map(|(_, w)| w).collect::<Vec<_>>().join("_")
}

/// What two twins are both called, once the one word that tells them apart is gone.
fn twin_name(a: &str, b: &str) -> Option<String> {
    let word = a.split('_').zip(b.split('_')).position(|(a, b)| a != b)?;
    let shared = without_word(a, word);
    (shared == without_word(b, word)).then_some(shared)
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
pub(super) fn pattern_stem(name: &str) -> Option<&str> {
    let cut = |name| match str::rsplit_once(name, '_') {
        Some((stem, copy))
            if !stem.is_empty() && !copy.is_empty() && copy.bytes().all(|b| b.is_ascii_digit()) =>
        {
            Some(stem)
        }
        _ => None,
    };
    let stem = cut(name)?;
    Some(cut(stem).unwrap_or(stem))
}

/// A lone part keeps its own name; a group takes the one its source line declares.
pub(super) fn part_row_name(s: &AppState, members: &[usize]) -> String {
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
        let second = &s.mesh.parts[members[1]].name;
        return match pattern_stem(&first.name) {
            Some(stem) if pattern_stem(second) == Some(stem) => stem.to_string(),
            _ => twin_name(&first.name, second).unwrap_or_else(|| first.name.clone()),
        };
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
    let tally = if s.v6_drag_pending() {
        "before this drag".to_string()
    } else {
        format!("{} of {}", s.proof.pass_count, s.proof.checks.len())
    };
    let mut sec = col()
        .gap(1.0)
        .child(section_label("Checks", Some(tally), p));
    if s.proof.checks.is_empty() {
        return sec.child(empty_note("No checks for this file", p));
    }

    // Room for label + value inside one row, after paddings, glyph and gaps. Values are chosen to
    // fit it; one that still doesn't takes the next line, and never meets the label.
    let budget = frame.sidebar - 16.0 - 16.0 - 13.0 - 8.0 - 8.0;
    let beside = |value: El| value.align(Align::End).wrap().min_w(0.0).shrink();
    // Under a folded parts list, a page of passes would push the last of the pins out of view.
    let crowded = s.sidecar.pins.len() > 2 && part_rows(s).len() > PARTS_SHOWN + 2;
    let long = if crowded { PASSES_SHOWN + 2 } else { LONG_LIST };
    let (rows, folded) = check_rows(&s.proof.checks, long);
    for CheckRow { first, label, help } in rows {
        let idx = first;
        let chk = &s.proof.checks[idx];
        let passed = chk.severity == Severity::Pass;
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
                .py(if passed { 3.5 } else { 4.0 })
                .items_start()
                .help(help)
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
    if folded > 0 {
        sec = sec.child(
            list_row("checks_passed".to_string(), false, p)
                .py(3.5)
                .help("See every check in the proof audit")
                .on_press(|st: &mut AppState| st.set_tab(Tab::TryIt))
                .child(severity_glyph(Severity::Pass, 13.0, p))
                .child(
                    text(format!("{folded} more passed"))
                        .font(BODY)
                        .color(p.text_muted),
                ),
        );
    }
    sec
}

/// One line of the checks list. Identical bores that all pass share one.
pub(super) struct CheckRow {
    /// The check its figures and its face come from.
    pub(super) first: usize,
    pub(super) label: String,
    help: String,
}

/// The rows of the checks list and how many checks the last one folds away. Only a list of more
/// than `long` that passes throughout is shortened here, so the pins under it stay in view.
pub(super) fn check_rows(checks: &[CheckItem], long: usize) -> (Vec<CheckRow>, usize) {
    let (order, folded) = check_order(checks);
    let one = |idx: usize| CheckRow {
        first: idx,
        label: check_label(&checks[idx], checks),
        help: checks[idx].title.clone(),
    };
    if folded > 0 || order.len() <= long || order.iter().any(|&i| is_open(&checks[i])) {
        return (order.into_iter().map(one).collect(), folded);
    }
    let mut rows: Vec<(CheckRow, Vec<usize>)> = Vec::new();
    for idx in order {
        let next = one(idx);
        if let Some((row, members)) = rows.last_mut()
            && let Some((stem, at, tail)) = numbered(&next.label)
            && let Some((first_stem, start, first_tail)) =
                numbered(&check_label(&checks[row.first], checks))
            && (stem, tail) == (first_stem, first_tail)
            && at == start + members.len()
            && checks[idx].code == checks[row.first].code
            && checks[idx].measured == checks[row.first].measured
        {
            members.push(idx);
            row.label = format!("{stem}{start}–{stem}{at}{tail}");
            row.help = format!("{} checks, all with this result", members.len());
        } else {
            rows.push((next, vec![idx]));
        }
    }
    let rest = rows.split_off(rows.len().min(PASSES_SHOWN));
    let folded = rest.iter().map(|(_, members)| members.len()).sum();
    (rows.into_iter().map(|(row, _)| row).collect(), folded)
}

/// `M3 fit` taken apart into `M`, 3 and ` fit`.
fn numbered(label: &str) -> Option<(&str, usize, &str)> {
    let from = label.find(|c: char| c.is_ascii_digit())?;
    let digits = label[from..].bytes().take_while(u8::is_ascii_digit).count();
    let number = label[from..from + digits].parse().ok()?;
    let (stem, tail) = (&label[..from], &label[from + digits..]);
    (!stem.is_empty() && tail.starts_with(' ')).then_some((stem, number, tail))
}

fn is_open(chk: &CheckItem) -> bool {
    chk.severity != Severity::Pass
}

/// A checks list longer than this does not stand open.
pub(super) const LONG_LIST: usize = 12;

/// How many rows of passes a folded list still shows.
const PASSES_SHOWN: usize = 6;

/// The order checks are read in: what failed, then what needs a look, then what passed. A long
/// list folds its passes into one row, and the second number says how many.
pub(super) fn check_order(checks: &[CheckItem]) -> (Vec<usize>, usize) {
    let mut order: Vec<usize> = (0..checks.len()).collect();
    order.sort_by_key(|&idx| match checks[idx].severity {
        Severity::Fail => 0,
        Severity::Warn => 1,
        Severity::Pass => 2,
    });
    let open = checks.iter().filter(|c| is_open(c)).count();
    let folded = if checks.len() > LONG_LIST && open > 0 {
        checks.len() - open
    } else {
        0
    };
    order.truncate(checks.len() - folded);
    (order, folded)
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
                .py(5.0)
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

pub(super) fn pin_badge(
    number: usize,
    size: f32,
    selected: bool,
    resolved: bool,
    p: &Palette,
) -> El {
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
