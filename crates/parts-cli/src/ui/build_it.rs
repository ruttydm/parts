//! The Build It tab: the estimate, the slicer settings, the exports and the bill of materials.

use super::controls::{
    choice, fact, measure, segmented, severity_glyph, soft_button, stat, switch,
};
use super::lifecycle::{card_leads, lifecycle_section};
use super::plate::plate_pane;
use super::sidebar::Process;
use super::words::{plural, thousands, typographic};
use super::{
    BODY, Frame, LABEL, META, META_NUM, META_STRONG, MONO_ADVANCE, MONO_SMALL, SETTING_LABEL_W,
    STAT, TITLE, TITLE_SMALL,
};
use crate::multiphysics;
use crate::state::AppState;
use crate::theme::Palette;
use parts_fab::{
    BomRow, CncPostProcessor, InfillPattern, OrientationRecommendation, SeamStyle, SupportStyle,
};
use parts_lang::{AssemblyFactoryReport, BatchCurvePoint, BreakEvenCrossing, FabProcess};
use parts_proof::Severity;
use rune::{Align, Color, El, ScrollSpec, col, el, row, text};
use std::collections::BTreeSet;
use std::path::PathBuf;

pub(super) fn build_it_tab(s: &AppState, p: &Palette, frame: Frame) -> El {
    let left_w = frame.plate_w();
    row()
        .key("tab_body_build")
        .grow(1.0)
        .min_h(0.0)
        .min_w(0.0)
        .child(plate_pane(s, p, left_w, frame.content_h()).w(left_w))
        .child(build_summary(s, p, frame).w(0.0).grow(1.0))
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

    let leads = card_leads(s);
    let after = lifecycle_section(s, p, frame);
    let (before, after) = if leads { (after, None) } else { (None, after) };

    const EXPORT_GAP: f32 = 6.0;
    let room = frame.content_w() - frame.plate_w() - frame.summary_pad() * 2.0;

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
                .w((room - EXPORT_GAP * 4.0) / 5.0 * 2.0 + EXPORT_GAP)
                .h(32.0)
                .help("Dimensioned shop drawing with sections and tolerances")
                .on_press(|st: &mut AppState| {
                    if let Err(err) = st.export_drawing_pdf() {
                        st.status_toast = Some(format!("Drawing PDF failed: {err}"));
                    }
                })
                .child(text("Drawing PDF").font(LABEL).color(p.text)),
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
        .child(export_grid(&export_formats(s), room, EXPORT_GAP, p).mt(EXPORT_GAP))
        .children(
            s.doc
                .cam_setup
                .is_some()
                .then(|| cam_build_section(s, p))
                .flatten()
                .map(|cam| cam.mt(14.0)),
        )
        .children(
            s.v4_declarations()
                .factory
                .is_some()
                .then(|| factory_section(s, p, room))
                .flatten()
                .map(|batch| batch.mt(14.0)),
        )
        .children(harness_build_section(s, p).map(|h| h.mt(12.0)))
        .children(shop_summary(s, p).map(|facts| facts.mt(12.0)))
        .children(before.map(|card| card.mt(14.0)))
        .child(bill_of_materials(s, p, frame).mt(18.0))
        .children(
            s.doc
                .cam_setup
                .is_none()
                .then(|| cam_build_section(s, p))
                .flatten()
                .map(|cam| cam.mt(14.0)),
        )
        .children(
            s.v4_declarations()
                .factory
                .is_none()
                .then(|| factory_section(s, p, room))
                .flatten()
                .map(|batch| batch.mt(14.0)),
        )
        .children(after.map(|card| card.mt(14.0)))
}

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
fn factory_section(s: &AppState, p: &Palette, room: f32) -> Option<El> {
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

/// One file the model can be written to.
pub(super) struct ExportFormat {
    key: &'static str,
    pub(super) label: &'static str,
    help: &'static str,
    write: fn(&mut AppState) -> Result<PathBuf, String>,
}

/// The formats that make sense for this model, whole-model formats first. A flat pattern needs
/// sheet metal, a robot description needs something that moves, and AP242 carries the tolerances
/// a machine shop asks for.
pub(super) fn export_formats(s: &AppState) -> Vec<ExportFormat> {
    let sheet = !s.doc.sheet_decls.is_empty()
        || s.mesh
            .parts
            .iter()
            .any(|part| Process::of_part(part) == Process::Sheet);
    let format = |key, label, help, write| ExportFormat {
        key,
        label,
        help,
        write,
    };
    let all = [
        (
            true,
            format(
                "export_step_btn",
                "STEP",
                "Exact solid for other CAD tools",
                |st| st.export_artifact("step"),
            ),
        ),
        (
            s.has_cam_or_cnc(),
            format(
                "export_ap242_btn",
                "AP242",
                "STEP with tolerances and colours, for a machine shop",
                |st| st.export_artifact("ap242"),
            ),
        ),
        (
            true,
            format("export_3mf_btn", "3MF", "Mesh for another slicer", |st| {
                st.export_artifact("3mf")
            }),
        ),
        (
            true,
            format("export_stl_btn", "STL", "Plain triangle mesh", |st| {
                st.export_artifact("stl")
            }),
        ),
        (
            s.has_articulated_joint(),
            format(
                "export_urdf_btn",
                "URDF",
                "Robot description for ROS, Isaac Sim or MuJoCo",
                |st| st.export_artifact("urdf"),
            ),
        ),
        (
            sheet,
            format(
                "export_dxf_btn",
                "DXF",
                "Flat pattern for laser cutting",
                |st| st.export_artifact("dxf"),
            ),
        ),
        (
            sheet,
            format(
                "export_cut_pdf_btn",
                "1:1 PDF",
                "Sheet-metal cut template at true size, on A4",
                |st| st.export_artifact("cut-pdf"),
            ),
        ),
        (
            true,
            format("export_bom_btn", "BOM", "Bill of materials as TOML", |st| {
                st.export_bom_file("toml")
            }),
        ),
        (
            s.mesh.parts.len() > 1,
            format(
                "export_guide_pdf_btn",
                "Guide PDF",
                "Assembly guide as a printable A4 PDF",
                AppState::export_guide_pdf,
            ),
        ),
    ];
    all.into_iter()
        .filter_map(|(relevant, format)| relevant.then_some(format))
        .collect()
}

/// One row where every name fits its cell, two even rows otherwise. In an odd set the last format
/// takes the spare cell, so the grid ends flush.
fn export_grid(formats: &[ExportFormat], room: f32, gap: f32, p: &Palette) -> El {
    /// `Guide PDF` with a little air around it.
    const LEAST_W: f32 = 68.0;
    let fits = (((room + gap) / (LEAST_W + gap)).floor() as usize).min(5);
    let per_row = if formats.len() <= fits {
        formats.len()
    } else {
        formats.len().div_ceil(2)
    };
    let cell_w = (room - gap * (per_row - 1) as f32) / per_row as f32;
    let mut grid = col().key("export_formats").w_full().gap(gap);
    for (at, chunk) in formats.chunks(per_row).enumerate() {
        let mut line = row().w_full().gap(gap);
        for (idx, format) in chunk.iter().enumerate() {
            let last = at * per_row + idx + 1 == formats.len();
            let spare = if last { per_row - chunk.len() } else { 0 };
            let (label, write) = (format.label, format.write);
            line = line.child(
                soft_button(format.key, p)
                    .w(cell_w + spare as f32 * (cell_w + gap))
                    .h(28.0)
                    .help(format.help)
                    .on_press(move |st: &mut AppState| {
                        if let Err(err) = write(st) {
                            st.status_toast = Some(format!("{label} export failed: {err}"));
                        }
                    })
                    .child(text(label).font(LABEL).color(p.text)),
            );
        }
        grid = grid.child(line);
    }
    grid
}

/// The machining card, for models with something to mill or a `cam` block.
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
            (
                if ok { Severity::Pass } else { Severity::Fail },
                badge,
                line,
            )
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
                            .help("CNC program with a setup sheet")
                            .on_press(|st: &mut AppState| {
                                if let Err(err) = st.export_cam_gcode() {
                                    st.status_toast = Some(format!("CAM export failed: {err}"));
                                }
                            })
                            .child(text("Export .nc").font(LABEL).color(p.text)),
                    )
                    .child(
                        soft_button("btn_preview_cam_3d", p)
                            .fill(p.on_panel())
                            .grow(1.0)
                            .w(0.0)
                            .h(28.0)
                            .help("Watch the stock come off in the viewport")
                            .on_press(AppState::preview_cam_in_3d)
                            .child(text("Preview in 3D").font(LABEL).color(p.text)),
                    ),
            ),
    )
}

/// Whether the heaviest cut runs quietly, and what to change when it does not.
pub(super) fn chatter_words(phys: &parts_sim::MillingPhysicsReport) -> (Severity, String) {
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
        format!(
            "{} stays below its chatter limit",
            bundle.analyzed_operation
        )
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
pub(super) fn orientation_advice(
    rec: &OrientationRecommendation,
    has_fea: bool,
) -> (String, Option<String>) {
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
pub(super) fn bom_spec(item: &BomRow) -> String {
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
            .child(num(
                format!("{mass:.*} g", usize::from(mass < 1000.0)),
                mass_w,
                p.text_muted,
            ))
            .child(num(format!("€{:.2}", s.fab.total_cost_eur), cost_w, p.text)),
    )
}
