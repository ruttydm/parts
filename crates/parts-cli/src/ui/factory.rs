//! What a batch costs, and where one way of making it overtakes another.

use super::controls::{fact, severity_glyph, soft_button};
use super::sidebar::Process;
use super::words::{plural, thousands};
use super::{LABEL, META, META_NUM, MONO_ADVANCE, MONO_SMALL, TITLE, TITLE_SMALL};
use crate::state::AppState;
use crate::theme::Palette;
use parts_lang::{AssemblyFactoryReport, BatchCurvePoint, BreakEvenCrossing, FabProcess};
use parts_proof::Severity;
use rune::{El, col, row, text};
use std::collections::BTreeSet;
use std::path::PathBuf;

/// Whether more than one kind of workshop has a hand in this model.
fn takes_several_shops(s: &AppState) -> bool {
    let shops: BTreeSet<u8> = s
        .mesh
        .parts
        .iter()
        .filter_map(|part| match Process::of_part_in_doc(part, &s.doc) {
            Process::Print | Process::Tpms => Some(0),
            Process::Cnc => Some(1),
            Process::Sheet => Some(2),
            Process::Pcb => Some(3),
            Process::Wire | Process::Std | Process::Buy => None,
        })
        .collect();
    shops.len() > 1
}

/// One, a hundred and a thousand where the file asks for them, otherwise the ends of its curve and
/// its middle.
pub(super) fn batch_points(curve: &[BatchCurvePoint]) -> Vec<&BatchCurvePoint> {
    let usual: Vec<_> = curve
        .iter()
        .filter(|point| matches!(point.qty, 1 | 100 | 1000))
        .collect();
    if usual.len() == 3 || curve.len() <= 3 {
        return if usual.len() == 3 {
            usual
        } else {
            curve.iter().collect()
        };
    }
    vec![&curve[0], &curve[curve.len() / 2], &curve[curve.len() - 1]]
}

/// `100`, `1k`, `2.5k`.
pub(super) fn batch_size(qty: u32) -> String {
    match qty {
        0..1000 => qty.to_string(),
        _ if qty.is_multiple_of(1000) => format!("{}k", qty / 1000),
        _ if qty.is_multiple_of(100) => format!("{:.1}k", f64::from(qty) / 1000.0),
        _ => thousands(qty as f32, 0),
    }
}

fn process_name(process: FabProcess) -> &'static str {
    match process {
        FabProcess::Fdm => "FDM",
        FabProcess::Sla => "SLA",
        FabProcess::Mjf => "MJF",
        FabProcess::Cnc3Axis => "3-axis CNC",
        FabProcess::Cnc5Axis => "5-axis CNC",
        FabProcess::SheetMetal => "sheet metal",
        FabProcess::Pcba => "PCBA",
        FabProcess::InjectionMold => "molding",
    }
}

/// The first quantity at which paying for a mold is worth it, or where no part gets there, the
/// last change of process that is. Crossings a third process undercuts say nothing useful.
pub(super) fn turning_point(report: &AssemblyFactoryReport) -> Option<&BreakEvenCrossing> {
    let worth = || report.break_even_crossings.iter().filter(|c| c.optimal);
    worth()
        .find(|c| c.to == FabProcess::InjectionMold)
        .or_else(|| worth().next_back())
}

/// What one costs when many are made. Shown for a file that asks with a `factory` block, and for
/// a model that several workshops share.
pub(super) fn factory_section(s: &AppState, p: &Palette, room: f32) -> Option<El> {
    if s.v4_declarations().factory.is_none() && !takes_several_shops(s) {
        return None;
    }
    let report = s.v4_factory_report()?;
    let unpriced = report
        .diagnostics
        .iter()
        .filter(|note| note.contains("missing price"))
        .count();
    let basis = format!("{} · {} rates", report.region, report.provider);
    // A subtotal that leaves hardware out never passes for the whole price.
    let status = if unpriced > 0 {
        row()
            .gap(5.0)
            .items_center()
            .help(format!(
                "{basis}. {unpriced} {} no price and are left out",
                plural(unpriced, "part has", "parts have")
            ))
            .child(severity_glyph(Severity::Warn, 12.0, p))
            .child(
                text(format!("#APPROX! {unpriced} unpriced"))
                    .font(MONO_SMALL)
                    .color(p.text),
            )
    } else {
        row().child(text(basis).font(META).color(p.text_dim))
    };

    let mut prices = row().key("factory_prices").w_full().gap(12.0);
    for point in batch_points(&report.batch_curve) {
        prices = prices.child(
            col()
                .w(0.0)
                .grow(1.0)
                .gap(3.0)
                .help(format!(
                    "€{} for all {}, in {} {}. Setup and tooling included, assembly work not",
                    thousands(point.batch_cost_eur as f32, 0),
                    thousands(point.qty as f32, 0),
                    point.lead_time_days,
                    plural(point.lead_time_days as usize, "day", "days"),
                ))
                .child(
                    text(format!("Qty {}", batch_size(point.qty)))
                        .font(META_NUM)
                        .color(p.text_dim),
                )
                .child(
                    text(format!("€{}", thousands(point.unit_cost_eur as f32, 2)))
                        .font(TITLE.features("'tnum' 1"))
                        .color(p.text),
                ),
        );
    }

    let turning = turning_point(report).map(|crossing| {
        let to = process_name(crossing.to);
        let at = thousands(crossing.qty as f32, 0);
        let long = format!(
            "{} · {} → {to} at {at}",
            crossing.part,
            process_name(crossing.from)
        );
        let short = format!("{} · {to} at {at}", crossing.part);
        // Beside the label, inside the card.
        let budget = room - 22.0 - 72.0;
        let fits = long.chars().count() as f32 * MONO_SMALL.size * MONO_ADVANCE <= budget;
        fact(
            "Break-even",
            text(if fits { long } else { short })
                .font(MONO_SMALL)
                .color(p.text),
            p,
        )
        .key("factory_break_even")
        .help("From this quantity on, the second process is the cheaper one for this part")
    });

    let export = |key: &'static str,
                  label: &'static str,
                  help: &'static str,
                  write: fn(&mut AppState) -> Result<PathBuf, String>| {
        soft_button(key, p)
            .fill(p.on_panel())
            .grow(1.0)
            .w(0.0)
            .h(28.0)
            .help(help)
            .on_press(move |st: &mut AppState| {
                if let Err(err) = write(st) {
                    st.status_toast = Some(format!("{label} failed: {err}"));
                }
            })
            .child(text(label).font(LABEL).color(p.text))
    };
    let mut exports = row().w_full().gap(6.0).child(export(
        "export_assembly_html_btn",
        "Assembly HTML",
        "Interactive assembly manual, as one page for the workbench",
        AppState::export_assembly_html,
    ));
    // It compares the file with its last commit, so there has to be one.
    if s.doc.source_path.is_some() {
        exports = exports.child(export(
            "export_pr_bundle_btn",
            "PR bundle",
            "3D review of the file against its last commit, as one page",
            AppState::export_pr_bundle,
        ));
    }

    Some(
        col()
            .key("build_factory_section")
            .w_full()
            .px(11.0)
            .py(10.0)
            .gap(9.0)
            .radius(p.rounded(1.2))
            .fill(p.panel)
            .border(1.0, p.border)
            .child(
                row()
                    .w_full()
                    .items_center()
                    .justify_between()
                    .child(text("Batch economics").font(TITLE_SMALL).color(p.text))
                    .child(status),
            )
            .child(prices)
            .children(turning)
            .child(exports),
    )
}
