//! What becomes of the product after the bench: the three lifecycle lenses, the compliance and
//! feel row in Try It, and the lifecycle card in Build It.
//!
//! These are screens on declared or assumed conditions. An assumed one says so and never wears a
//! pass, and a part without data counts as open, never as clear.

use super::controls::{
    Glyph, glyph, measure, sans_width, severity_color, severity_glyph, soft_button,
};
use super::overlays::LabReadout;
use super::words::{capitalised, plural, typographic};
use super::{Frame, META, META_NUM, META_STRONG, TITLE, TITLE_SMALL};
use crate::state::AppState;
use crate::theme::Palette;
use parts_geom::PartKind;
use parts_lang::V7Declarations;
use parts_proof::{CheckItem, DiagnosticCode, Severity, env_audit::Conductor};
use parts_view::RenderMode;
use rune::{Color, El, col, row, text};
use std::path::PathBuf;

pub(super) fn supports(mode: RenderMode) -> bool {
    crate::state::lifecycle::supports(mode)
}

fn declared(s: &AppState) -> V7Declarations {
    parts_lang::parse_v7_declarations(&s.doc.source)
}

/// Whether the workshop makes anything of metal. A bought bearing is nobody's casting, and
/// carbon-filled nylon conducts without being a metal.
pub(super) fn makes_metal(s: &AppState) -> bool {
    s.mesh.parts.iter().any(|part| {
        matches!(part.kind, PartKind::Printed)
            && Conductor::parse(&part.material).is_some_and(|c| c != Conductor::Graphite)
    })
}

/// What needs a person, split into what was found and what could not be judged for want of data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(super) struct Open {
    pub(super) found: usize,
    pub(super) unknown: usize,
}

impl Open {
    pub(super) fn of(checks: &[CheckItem]) -> Self {
        use DiagnosticCode::{Approx, Cal, Ref, Solid, Unit};
        let open = checks.iter().filter(|c| c.severity != Severity::Pass);
        let (unknown, found): (Vec<_>, Vec<_>) =
            open.partition(|c| matches!(c.code, Approx | Cal | Ref | Solid | Unit));
        Self {
            found: found.len(),
            unknown: unknown.len(),
        }
    }

    /// `9 to review, 27 not assessed`, without the half that is zero.
    fn words(self) -> String {
        match (self.found, self.unknown) {
            (0, 0) => "to review".to_string(),
            (found, 0) => format!("{found} to review"),
            (0, unknown) => format!("{unknown} not assessed"),
            (found, unknown) => format!("{found} to review, {unknown} not assessed"),
        }
    }
}

/// An engine summary such as `iec62368 · 111 checks at 40 °C · review` in plain words. Counts of
/// nothing drop out, and `review` becomes what there is to review.
pub(super) fn plain_summary(raw: &str, open: Open) -> String {
    let (body, review) = match raw.strip_suffix(" · review") {
        Some(body) => (body, true),
        None => (raw, false),
    };
    let mut facts: Vec<String> = Vec::new();
    let mut counted = false;
    for (at, fact) in body.split(" · ").enumerate() {
        let (count, rest) = fact.split_once(' ').unwrap_or((fact, ""));
        let count = count.parse::<usize>().ok();
        facts.push(match (fact, count, rest) {
            ("iec62368", ..) => "IEC 62368".to_string(),
            ("en71", ..) => "EN 71".to_string(),
            ("ul94", ..) => "UL 94".to_string(),
            ("ce", ..) => "CE".to_string(),
            ("lpbf", ..) => "LPBF".to_string(),
            (_, Some(0), "pairs" | "polymer checks") => continue,
            (_, Some(n), "pairs") => format!("{n} metal {}", plural(n, "pair", "pairs")),
            (_, Some(n), "polymer checks") => {
                format!("{n} polymer {}", plural(n, "check", "checks"))
            }
            (_, Some(0), "findings") => "no findings".to_string(),
            (_, Some(n), "findings") => {
                counted = true;
                format!("{n} {} to review", plural(n, "finding", "findings"))
            }
            _ if at == 0 => capitalised(fact),
            _ => fact.to_string(),
        });
    }
    if review && !counted {
        facts.push(open.words());
    } else if facts.len() == 1 {
        facts.push("nothing to assess".to_string());
    }
    facts.join(" · ")
}

/// What the lifecycle overlay on screen came to, in one line.
pub(super) fn lifecycle_readout(s: &AppState) -> Option<LabReadout> {
    let mode = s.render_mode();
    if let Some(err) = &s.preview_error {
        return Some(LabReadout {
            severity: Some(Severity::Warn),
            figures: typographic(err.lines().next().unwrap_or(err)),
            note: None,
            help: err.clone(),
        });
    }
    let raw = s.v7_overlay_readout(mode)?;
    // A block may leave its most important field out, and the engine then fills it in.
    let decl = declared(s);
    let env = decl.env.as_ref().is_some_and(|b| b.environment.is_some());
    let process = decl.metal_fab.as_ref().is_some_and(|b| b.process.is_some());
    let (open, note, help) = match mode {
        RenderMode::SafetyCompliance => (
            s.v7_compliance_report().map(|r| Open::of(&r.checks)),
            // The temperature and the length of the touch are never read from the file.
            Some("Assumed 10 s touch"),
            "Hot surfaces, closing gaps, small parts and material declarations. A screen to find \
             what to look at, not a certificate. Live parts behind an opening are only probed \
             where the file names them",
        ),
        RenderMode::EnvCorrosion => (
            s.v7_env_report().map(|r| Open::of(&r.checks)),
            (!env).then_some("Assumed indoor use"),
            "Unlike metals that touch, and polymers in chemicals or sunlight. A material without \
             data is painted like a hazard until the file names a known grade",
        ),
        _ => (
            Ok(Open::default()),
            (!process).then_some("Assumed A356 casting"),
            "Only the largest metal part, as if it were made this way: sections that freeze last, \
             weld distortion, or powder that cannot get out",
        ),
    };
    let open = open.unwrap_or_default();
    let severity = if !raw.ends_with(" · review") {
        // Only an environment the file declares can come out clear. The other two screens stand on
        // an assumed touch, or on one part of many.
        (mode == RenderMode::EnvCorrosion && env).then_some(Severity::Pass)
    } else if mode == RenderMode::EnvCorrosion && env && open.found > 0 {
        Some(Severity::Fail)
    } else {
        Some(Severity::Warn)
    };
    Some(LabReadout {
        severity,
        figures: plain_summary(&raw, open),
        note: note.map(str::to_string),
        help: help.to_string(),
    })
}

/// One entry of a colour key: its word, its colour, and what that colour runs into.
pub(super) type KeyEntry = (&'static str, Color, Option<Color>);

/// The colour key of a lifecycle lens, from low risk to hazard. The swatches match `field_color`
/// in the viewport shader, and the last one is the grey of parts outside the screen. `None` where
/// there is no result to explain.
pub(super) fn lifecycle_keys(s: &AppState, p: &Palette) -> Option<Vec<KeyEntry>> {
    let mode = s.render_mode();
    if !supports(mode) || s.preview_error.is_some() {
        return None;
    }
    let ink = Color::srgb_u8;
    let mut keys = match mode {
        RenderMode::SafetyCompliance => vec![
            ("Low", ink(26, 122, 140), None),
            ("Caution", ink(255, 163, 10), None),
            ("Hazard", ink(252, 8, 46), None),
        ],
        RenderMode::EnvCorrosion => vec![
            ("Low", ink(194, 232, 222), Some(ink(31, 168, 138))),
            ("Caution", ink(209, 117, 46), None),
            // The audit paints a material it does not know at full risk.
            ("Hazard or unknown", ink(156, 10, 69), None),
        ],
        _ => vec![
            ("Low", ink(61, 102, 173), None),
            ("Caution", ink(255, 209, 31), None),
            ("Hazard", ink(255, 64, 10), Some(ink(255, 232, 184))),
        ],
    };
    keys.push(not_assessed(p));
    Some(keys)
}

/// The grey of parts a screen leaves out.
pub(super) fn not_assessed(p: &Palette) -> KeyEntry {
    let grey = if p.is_dark {
        Color::srgb_u8(117, 122, 128)
    } else {
        Color::srgb_u8(179, 184, 189)
    };
    ("Not assessed", grey, None)
}

/// Whether there is something on this model to press, or the file asks for one of these screens.
/// A bracket has no click.
pub(super) fn has_controls(s: &AppState) -> bool {
    const CONTROLS: [&str; 10] = [
        "keycap", "keycaps", "button", "buttons", "knob", "knobs", "switch", "switches", "detent",
        "detents",
    ];
    s.mesh.parts.iter().any(|part| {
        part.name.contains("snap_dome")
            || part
                .name
                .split(|c: char| !c.is_alphanumeric())
                .any(|word| CONTROLS.contains(&word))
    }) || {
        let decl = declared(s);
        decl.comply.is_some() || decl.feel.is_some()
    }
}

/// What the compliance and feel row adds to the bench, its gap included.
pub(super) fn feel_row_h(s: &AppState, frame: Frame) -> f32 {
    match (has_controls(s), frame.short()) {
        (false, _) => 0.0,
        (true, true) => 27.0,
        (true, false) => 39.0,
    }
}

/// The compliance and feel status, fullest wording first.
pub(super) struct FeelStatus {
    pub(super) severity: Option<Severity>,
    pub(super) wordings: [String; 2],
    help: String,
}

pub(super) fn feel_status(s: &AppState) -> FeelStatus {
    let raw = s.v7_compliance_summary();
    let review = raw.ends_with(" · review") || s.v7_compliance_report().is_err();
    let open = s.v7_compliance_report().map(|r| Open::of(&r.checks));
    // Findings and gaps in the data together: the overlay tells them apart.
    let safety = match open.map(|open| open.found + open.unknown) {
        Ok(_) if !review => ["No findings"; 2].map(str::to_string),
        Ok(0) => ["To review"; 2].map(str::to_string),
        Ok(n) => [
            format!("{n} {} open", plural(n, "check", "checks")),
            format!("{n} open"),
        ],
        Err(_) => ["Not screened"; 2].map(str::to_string),
    };
    let assumed = declared(s).feel.is_none();
    let tactile = s.v7_feel_report().ok().and_then(|r| r.tactile.as_ref());
    let feel_review = s.v7_feel_summary().ends_with(" · review");
    let [long, short] = match tactile {
        Some(t) if assumed => [(); 2].map(|()| format!("assumed click {:.1} N", t.peak_force_n)),
        Some(t) => {
            let click = format!("click {:.1} N", t.peak_force_n);
            [format!("{click}, {:.0}% snap", t.snap_ratio * 100.0), click]
        }
        None => ["no click result", "no click"].map(str::to_string),
    };
    FeelStatus {
        severity: (review || feel_review || tactile.is_none()).then_some(Severity::Warn),
        wordings: [
            format!("{} · {long}", safety[0]),
            format!("{} · {short}", safety[1]),
        ],
        help: format!(
            "Compliance: {}. Feel: {}{}",
            typographic(&raw),
            s.v7_feel_summary().replace('_', " "),
            if assumed {
                ", for a standard snap dome, because the file declares no `feel` block"
            } else {
                ""
            }
        ),
    }
}

/// Says where a file went, or why it did not get there.
fn tell(s: &mut AppState, what: &str, outcome: Result<PathBuf, String>) {
    s.status_toast = Some(match outcome {
        Ok(path) => format!("Exported {}", path.display()),
        Err(why) => format!("{what} failed: {why}"),
    });
}

/// The bench's last row: whether the product is safe to touch, how its controls feel, and the
/// sound of one. Solved the first time the bench is drawn, never for another tab.
pub(super) fn feel_row(s: &AppState, p: &Palette, frame: Frame) -> Option<El> {
    const BUTTON: &str = "Click WAV";
    if !has_controls(s) {
        return None;
    }
    let status = feel_status(s);
    let short = frame.short();
    let around = 13.0 + 8.0 + 8.0 + sans_width(BUTTON, META.size) + 16.0;
    let budget = frame.bench_w() - 2.0 * frame.summary_pad() - around;
    let [long, brief] = status.wordings;
    let words = if sans_width(&long, META.size) <= budget {
        long
    } else {
        brief
    };
    let mark = match status.severity {
        Some(severity) => severity_glyph(severity, 13.0, p),
        None => glyph(Glyph::Caliper, 13.0, p.text_dim),
    };
    let mut lines = col().w(0.0).grow(1.0).gap(1.0);
    if !short {
        lines = lines.child(text("Compliance & feel").font(META).color(p.text_dim));
    }
    Some(
        row()
            .key("try_feel_row")
            .w_full()
            .gap(8.0)
            .items_center()
            .child(mark)
            .child(
                lines
                    .label("Compliance & feel")
                    .help(status.help)
                    .child(text(words).font(META_NUM).color(p.text)),
            )
            .child(
                soft_button("btn_click_wav", p)
                    .h(22.0)
                    .px(8.0)
                    .help("Export the sound of one press as a WAV file")
                    .on_press(|st: &mut AppState| {
                        let outcome = st.export_feel_wav();
                        tell(st, BUTTON, outcome);
                    })
                    .child(text(BUTTON).font(META_STRONG).color(p.text)),
            ),
    )
}

/// One figure on the lifecycle card, with what it stands on under it.
pub(super) struct Tile {
    pub(super) label: &'static str,
    /// The figure and its unit. A dash where there is none to give.
    pub(super) value: (String, &'static str),
    pub(super) note: String,
    pub(super) severity: Severity,
    help: String,
}

fn repair_tile(s: &AppState) -> Tile {
    let tile = |value, note: String, severity, help| Tile {
        label: "Right to repair",
        value,
        note,
        severity,
        help,
    };
    let none = || ("–".to_string(), "");
    match s.v7_repair_report() {
        Ok(r) if r.targets.is_empty() => tile(
            none(),
            "No wear part".to_string(),
            Severity::Pass,
            "Name the part to replace in a `repair` block to score its teardown".to_string(),
        ),
        Ok(r) if r.steps.is_empty() => tile(
            none(),
            "No way in found".to_string(),
            Severity::Warn,
            typographic(&s.v7_repair_summary()),
        ),
        Ok(r) => {
            let steps = r.steps.len();
            tile(
                (format!("{:.1}", r.score), "/10"),
                format!(
                    "{} s · {steps} {}",
                    r.total_seconds,
                    plural(steps, "step", "steps")
                ),
                if s.v7_repair_summary().ends_with(" · review") {
                    Severity::Warn
                } else {
                    Severity::Pass
                },
                format!(
                    "Taking out {}: how deep it sits, the screws and tools on the way, and what \
                     has to break",
                    r.targets.join(", ")
                ),
            )
        }
        Err(why) => tile(none(), "Not solved".to_string(), Severity::Warn, why),
    }
}

fn carbon_tile(s: &AppState, frame: Frame) -> Tile {
    let label = if frame.compact {
        "Carbon"
    } else {
        "Embodied carbon"
    };
    match s.v7_lca_report() {
        Ok(r) => {
            let missing = r.diagnostics.len();
            let kg = r.total_kg_co2e;
            Tile {
                label,
                value: (format!("{kg:.*}", if kg < 1.0 { 3 } else { 2 }), "kg CO₂e"),
                note: match missing {
                    0 => "All counted".to_string(),
                    n => format!("{n} not counted"),
                },
                severity: if s.v7_lca_summary().ends_with(" · review") {
                    Severity::Warn
                } else {
                    Severity::Pass
                },
                help: format!(
                    "Material, making and freight, up to the factory gate. {}{}",
                    typographic(&s.v7_lca_summary()),
                    if missing > 0 {
                        ". Parts without an emission factor are left out, so the whole is more"
                    } else {
                        ""
                    }
                ),
            }
        }
        Err(why) => Tile {
            label,
            value: ("–".to_string(), ""),
            note: "Not solved".to_string(),
            severity: Severity::Warn,
            help: why,
        },
    }
}

fn pack_tile(s: &AppState, decl: &V7Declarations) -> Tile {
    let foam = decl.pack.as_ref().and_then(|b| b.foam.as_deref());
    let foam = match foam {
        Some(name) if name.starts_with("pu") => "PU",
        _ => "EVA",
    };
    let tile = |value, note, severity, help| Tile {
        label: "ISTA-3A drop",
        value,
        note,
        severity,
        help,
    };
    let none = || ("–".to_string(), "");
    match s.v7_packaging_report() {
        Ok(r) if r.cradle.is_some() && !r.drops.is_empty() => {
            let peak = r.drops.iter().map(|d| d.result.peak_g).fold(0.0, f64::max);
            tile(
                (format!("{peak:.1}"), "G"),
                format!("{:.2} kg in {foam}", r.gross_kg),
                if s.v7_pack_summary().ends_with(" · review") {
                    Severity::Warn
                } else {
                    Severity::Pass
                },
                format!(
                    "The hardest of {} simulated drops, boxed and in {foam} foam. It sizes the \
                     cushion. A real pack still needs the drop rig",
                    r.drops.len()
                ),
            )
        }
        Ok(r) => tile(
            none(),
            "No pack fits".to_string(),
            Severity::Warn,
            typographic(&r.diagnostics.join(". ")),
        ),
        Err(why) => tile(none(), "Not solved".to_string(), Severity::Warn, why),
    }
}

pub(super) fn lifecycle_tiles(s: &AppState, frame: Frame) -> [Tile; 3] {
    [
        repair_tile(s),
        carbon_tile(s, frame),
        pack_tile(s, &declared(s)),
    ]
}

/// The card goes above the bill of materials where the file asks for it, or where the bill is so
/// long that nobody would reach the end.
pub(super) fn card_leads(s: &AppState) -> bool {
    const LONG_BILL: usize = 12;
    let decl = declared(s);
    s.fab.bom.len() > LONG_BILL
        || decl.repair.is_some()
        || decl.lca.is_some()
        || decl.pack.is_some()
}

/// What happens to the product once it is made: shipped, repaired, and counted.
pub(super) fn lifecycle_section(s: &AppState, p: &Palette, frame: Frame) -> Option<El> {
    const BUTTON: &str = "Packaging kit";
    if s.mesh.parts.is_empty() {
        return None;
    }
    let decl = declared(s);
    let assumed = decl.repair.is_none() || decl.lca.is_none() || decl.pack.is_none();
    let mut tiles = row().key("lifecycle_tiles").w_full().gap(12.0);
    for tile in lifecycle_tiles(s, frame) {
        let (figure, unit) = &tile.value;
        let value = if unit.is_empty() {
            text(figure).font(TITLE).color(p.text_muted)
        } else {
            measure(figure, unit, TITLE.features("'tnum' 1"), p)
        };
        tiles = tiles.child(
            col()
                .w(0.0)
                .grow(1.0)
                .gap(3.0)
                .help(tile.help)
                .child(text(tile.label).font(META).color(p.text_dim))
                .child(value)
                .child(text(tile.note).font(META_NUM).color(match tile.severity {
                    Severity::Pass => p.text_muted,
                    severity => severity_color(severity, p),
                })),
        );
    }
    // Without a cradle there is nothing to cut.
    let kit = s
        .v7_packaging_report()
        .is_ok_and(|report| report.cradle.is_some())
        .then(|| {
            soft_button("btn_packaging_kit", p)
                .fill(p.on_panel())
                .w_full()
                .h(28.0)
                .help("Carton and foam as cut files (DXF), and the foam cradle as STEP")
                .on_press(|st: &mut AppState| {
                    let outcome = st.export_packaging_pack();
                    tell(st, BUTTON, outcome);
                })
                .child(text(BUTTON).font(super::LABEL).color(p.text))
        });
    Some(
        col()
            .key("build_lifecycle_section")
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
                    .child(
                        text("Lifecycle & packaging")
                            .font(TITLE_SMALL)
                            .color(p.text),
                    )
                    .children(assumed.then(|| {
                        text("Assumed defaults")
                            .font(META)
                            .color(p.text_dim)
                            .help("What the file does not declare: EU grid, 500 km by truck, EVA foam in a plain carton")
                    })),
            )
            .child(tiles)
            .children(kit),
    )
}
