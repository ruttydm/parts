#![forbid(unsafe_code)]

//! The View tab: the lit stage, its floating controls, and the parameter tray.

use super::continuum;
use super::controls::{
    Glyph, SliderLook, divider, glyph, hairline, hud, hud_button, list_row, menu, nudge,
    quiet_button, sans_width, section_text, slider, soft_button, step_decimals,
};
use super::frontier::{preview_pill, relevance};
use super::hand::{dwell_reticle, hand_ghost};
use super::lifecycle::makes_metal;
use super::overlays::{
    caliper_pill, cam_stock_pill, face_sheet, lab_pill, mode_legend, pin_markers,
};
use super::sidebar::Process;
use super::words::{capitalised, plural, selected_face};
use super::{Frame, LABEL, META, META_STRONG, MONO, MONO_ADVANCE, MONO_SMALL};
use crate::multiphysics;
use crate::state::AppState;
use crate::theme::Palette;
use parts_view::{RenderMode, SectionAxis, VIEWPORT_SLOT, ViewPreset};
use rune::{
    Cursor, Drag, El, Phase, PointerButton, PointerEvent, ScrollSpec, Tx, WheelEvent, col, el, row,
    text,
};

pub(super) fn view_tab(s: &AppState, p: &Palette, frame: Frame) -> El {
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
                        .children(lab_pill(s, p, frame.content_w() - 28.0))
                        // Training belongs to the bench. Here the preview is only used.
                        .children(preview_pill(s, p).filter(|_| s.v6_surrogate.is_some()))
                        .children(caliper_pill(s, p, frame.content_w() - 28.0)),
                )
                .child(camera_dock(p))
                .children(hand_ghost(s, p, frame)),
        )
        .child(params_rail(s, p, frame))
}

/// The floating controls in the top left corner, one under the other, so none can cover the next
/// however long its words get.
pub(super) fn tool_stack() -> El {
    col()
        .key("viewport_tool_stack")
        .pin(Some(14.0), Some(14.0), None, None)
        .gap(8.0)
        .items_start()
        .hover_passes_below()
        .wheel_passes_below()
}

pub(super) const LENS_BUTTON: &str = "btn_overlay";

/// What a lens is about. The menu names the groups once a model has more lenses than fit a glance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Group {
    Making,
    Strength,
    InUse,
    HeatAndFlow,
    Fields,
}

impl Group {
    pub(super) fn title(self) -> &'static str {
        match self {
            Self::Making => "Making it",
            Self::Strength => "Strength",
            Self::InUse => "In use",
            Self::HeatAndFlow => "Heat and flow",
            Self::Fields => "Signals and fields",
        }
    }
}

/// One analysis the model can be coloured by.
pub(super) struct Lens {
    pub(super) group: Group,
    pub(super) key: &'static str,
    pub(super) label: &'static str,
    /// What it shows, in words that need no manual.
    pub(super) about: &'static str,
    pub(super) mode: RenderMode,
    pub(super) shortcut: Option<&'static str>,
}

/// The overlays that have something to say about this model, group by group. The one on screen is
/// always among them, so it can be read and switched off.
pub(super) fn lenses(s: &AppState) -> Vec<Lens> {
    let lens = |group, key, label, about, mode, shortcut| Lens {
        group,
        key,
        label,
        about,
        mode,
        shortcut,
    };
    let heated = multiphysics::doc_has_thermal_source(&s.doc);
    let printed = s.mesh.parts.iter().any(|part| {
        matches!(
            Process::of_part_in_doc(part, &s.doc),
            Process::Print | Process::Tpms
        )
    });
    let declared = s.v4_declarations();
    let molded = printed || declared.mold.is_some();
    // A board brings its own antennas and sensors, so it is worth a look before they are declared.
    let radiates =
        !declared.optics.is_empty() || !declared.rf.is_empty() || !s.doc.boards.is_empty();
    let frontier = relevance(s);
    let all = [
        (
            printed,
            lens(
                Group::Making,
                "mode_dfm",
                "Overhang",
                "Where a print needs support",
                RenderMode::DfmOverhang,
                Some("D"),
            ),
        ),
        (
            s.has_cam_or_cnc(),
            lens(
                Group::Making,
                "mode_cam",
                "CAM",
                "Stock left as the mill cuts",
                RenderMode::CamStock,
                None,
            ),
        ),
        (
            molded,
            lens(
                Group::Making,
                "mode_mold",
                "Mold fill",
                "How plastic would fill a mold",
                RenderMode::MoldFill,
                None,
            ),
        ),
        (
            true,
            lens(
                Group::Making,
                "mode_metrology",
                "Metrology",
                "How far a scan is from the model",
                RenderMode::MetrologyDev,
                None,
            ),
        ),
        (
            makes_metal(s),
            lens(
                Group::Making,
                "mode_metal_fab",
                "Metal fab risk",
                "Hot spots, warp and trapped powder",
                RenderMode::MetalFabRisk,
                None,
            ),
        ),
        (
            true,
            lens(
                Group::Strength,
                "mode_fea",
                "FEA",
                "Stress under the working load",
                RenderMode::FeaStress,
                Some("F"),
            ),
        ),
        (
            true,
            lens(
                Group::Strength,
                "mode_modal",
                "Modal",
                "How it moves when it vibrates",
                RenderMode::ModalMode,
                None,
            ),
        ),
        (
            true,
            lens(
                Group::Strength,
                "mode_topo",
                "Topo",
                "Which material carries the load",
                RenderMode::TopoDensity,
                None,
            ),
        ),
        (
            frontier.impact,
            lens(
                Group::InUse,
                "mode_impact",
                "Impact (MPM)",
                "Where a drop would crack it",
                RenderMode::MpmDamage,
                None,
            ),
        ),
        (
            frontier.life,
            lens(
                Group::InUse,
                "mode_life",
                "10-yr life",
                "Fatigue, layers and moisture",
                RenderMode::DurabilityRisk,
                None,
            ),
        ),
        (
            true,
            lens(
                Group::InUse,
                "mode_compliance",
                "Safety & compliance",
                "Touch, pinch and small parts",
                RenderMode::SafetyCompliance,
                None,
            ),
        ),
        (
            true,
            lens(
                Group::InUse,
                "mode_corrosion",
                "Corrosion & UV",
                "Metal pairs, chemicals and sun",
                RenderMode::EnvCorrosion,
                None,
            ),
        ),
        (
            heated,
            lens(
                Group::HeatAndFlow,
                "mode_thermal",
                "Thermal",
                "Temperature at full power",
                RenderMode::Thermal,
                None,
            ),
        ),
        (
            heated,
            lens(
                Group::HeatAndFlow,
                "mode_flow",
                "Flow",
                "Air speed along the surface",
                RenderMode::FlowVelocity,
                None,
            ),
        ),
        (
            frontier.battery,
            lens(
                Group::HeatAndFlow,
                "mode_battery",
                "Battery thermal",
                "What one failing cell heats up",
                RenderMode::BatteryThermal,
                None,
            ),
        ),
        (
            frontier.seal,
            lens(
                Group::HeatAndFlow,
                "mode_seal",
                "Seal / IP67",
                "Gasket and cold plate margin",
                RenderMode::MultiphaseSeal,
                None,
            ),
        ),
        (
            frontier.mach,
            lens(
                Group::HeatAndFlow,
                "mode_mach",
                "Mach / Shock",
                "Where the flow turns supersonic",
                RenderMode::CompressibleMach,
                None,
            ),
        ),
        (
            radiates,
            lens(
                Group::Fields,
                "mode_optics_rf",
                "Optics & RF",
                "What blocks a sensor or antenna",
                RenderMode::OpticsRf,
                None,
            ),
        ),
        (
            frontier.em,
            lens(
                Group::Fields,
                "mode_em",
                "EM field",
                "Where the housing radiates",
                RenderMode::EmField,
                None,
            ),
        ),
    ];
    let current = s.render_mode();
    let mut offered: Vec<Lens> = all
        .into_iter()
        .chain(continuum::lenses(s))
        .filter(|(relevant, lens)| *relevant || lens.mode == current)
        .map(|(_, lens)| lens)
        .collect();
    offered.sort_by_key(|lens| lens.group);
    offered
}

/// Two groups: what the model is coloured by, and the tools to look into it.
fn tool_dock(s: &AppState, p: &Palette) -> El {
    let mode = s.render_mode();
    let axis = s.section_axis();
    let word = |label: &'static str, active: bool| {
        text(label)
            .font(META_STRONG)
            .color(if active { p.text } else { p.text_muted })
    };
    let view = |key: &'static str, label: &'static str, target: RenderMode, help: &'static str| {
        let active = mode == target;
        hud_button(key, active, p)
            .px(9.0)
            .help(help)
            .on_press(move |st: &mut AppState| st.set_render_mode(target))
            .child(word(label, active))
    };
    let plain = matches!(mode, RenderMode::Shaded | RenderMode::SpatialDiff);
    let lens = (!plain)
        .then(|| lenses(s).into_iter().find(|lens| lens.mode == mode))
        .flatten();
    let lit = lens.is_some();
    let overlay = hud_button(LENS_BUTTON, lit || s.lens_menu_open, p)
        .pl(9.0)
        .pr(7.0)
        .gap(4.0)
        .label("Analysis overlay")
        .help("Colour the model by an analysis")
        .on_press(|st: &mut AppState| {
            let open = !st.lens_menu_open;
            st.close_menus();
            st.lens_menu_open = open;
        })
        .child(word(lens.map_or("Overlay", |lens| lens.label), lit))
        .child(glyph(
            Glyph::ChevronDown,
            10.0,
            if lit { p.text_muted } else { p.text_dim },
        ));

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

    hud(p)
        .key("viewport_toolbar")
        .child(view(
            "mode_shaded",
            "Shaded",
            RenderMode::Shaded,
            "The parts in their own colours",
        ))
        .child(view(
            "mode_diff",
            "Changes",
            RenderMode::SpatialDiff,
            "What moved since the kept file (C)",
        ))
        .child(overlay)
        .child(divider(p).mx(5.0))
        .child(hud_toggle(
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
            "Measure between two faces (M)",
            s.caliper_mode || s.caliper_measurement.is_some(),
            None,
            p,
            AppState::toggle_caliper_mode,
        ))
        .child(hud_toggle(
            "tool_hand",
            Glyph::Hand,
            "Hand & XR control (H) · Privacy: off until enabled",
            s.hand_enabled,
            None,
            p,
            AppState::toggle_hand_control,
        ))
}

/// The overlays, each with what it shows. Pressing the lit one gives the plain model back.
pub(super) fn lens_menu(s: &AppState, p: &Palette, frame: Frame) -> El {
    /// Up to this many read as one list.
    const GLANCE: usize = 10;
    const HEADING_H: f32 = 19.0;
    const GROUP_GAP: f32 = 7.0;
    const LEAST_ROW_H: f32 = 20.0;
    /// The two bars above the first row, the menu's own padding, and air under it.
    const AROUND: f32 = 114.0;
    let current = s.render_mode();
    let offered = lenses(s);
    // A long list closes up and gets headings, and still fits the smallest window.
    let grouped = offered.len() > GLANCE;
    let groups = offered.chunk_by(|a, b| a.group == b.group).count();
    let fit = |heading_h: f32| {
        let room = frame.height - AROUND - groups as f32 * (heading_h + 1.0);
        (room / offered.len() as f32 - 1.0).floor()
    };
    // The longest lists in the smallest window keep the groups and give up their names.
    let titled = fit(HEADING_H) >= LEAST_ROW_H;
    let row_h = if grouped {
        fit(if titled { HEADING_H } else { GROUP_GAP }).clamp(LEAST_ROW_H, 25.0)
    } else {
        28.0
    };
    let mut list = menu("lens_menu", LENS_BUTTON, 348.0, p);
    let mut group = None;
    for lens in offered {
        if grouped && group != Some(lens.group) {
            let first = group.is_none();
            group = Some(lens.group);
            if !titled {
                // A hairline where the next group starts.
                list = list.children((!first).then(|| {
                    col()
                        .h(GROUP_GAP)
                        .px(8.0)
                        .justify_center()
                        .child(hairline(p))
                }));
            } else {
                list = list.child(
                    row()
                        .h(HEADING_H)
                        .px(8.0)
                        .items_end()
                        .child(section_text(lens.group.title(), p).color(p.text_muted)),
                );
            }
        }
        let active = lens.mode == current;
        let target = if active {
            RenderMode::Shaded
        } else {
            lens.mode
        };
        list = list.child(
            list_row(lens.key.to_string(), active, p)
                .h(row_h)
                .on_press(move |st: &mut AppState| {
                    st.close_menus();
                    match target {
                        RenderMode::MetrologyDev => st.run_v4_metrology_preview(),
                        RenderMode::MoldFill => st.run_v4_mold_preview(),
                        RenderMode::OpticsRf => st.run_v4_optics_rf_preview(),
                        mode if crate::state::V6Preview::supports(mode) => st.run_v6_overlay(mode),
                        mode if super::lifecycle::supports(mode) => st.run_v7_overlay(mode),
                        mode if continuum::supports(mode) => st.run_v8_overlay(mode),
                        other => st.set_render_mode(other),
                    }
                })
                .child(text(lens.label).w(122.0).font(LABEL).color(p.text))
                .child(text(lens.about).font(META).color(p.text_muted))
                .child(el().grow(1.0))
                .children(
                    lens.shortcut
                        .map(|key| text(key).font(MONO_SMALL).color(p.text_muted)),
                ),
        );
    }
    list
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
pub(super) fn viewport_stage(s: &AppState, p: &Palette, frame: Frame, inspect: bool) -> El {
    let surface = rune::effect(VIEWPORT_SLOT)
        .key("cad_viewport")
        .w_full()
        .h_full()
        .cursor(Cursor::Grab)
        .pointer_buttons([PointerButton::Secondary, PointerButton::Middle])
        .on_layout(|st: &mut AppState, rect: [f32; 4]| st.set_viewport_rect(rect))
        .on_drag(
            |st: &mut AppState, d: &mut Drag, tx: &mut Tx| match d.phase {
                Phase::Down => {
                    st.notify_pointer_activity(st.hand_poll_secs);
                    st.drag_last = [d.x, d.y];
                }
                Phase::Move => {
                    st.notify_pointer_activity(st.hand_poll_secs);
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
                    st.notify_pointer_activity(st.hand_poll_secs);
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
            st.notify_pointer_activity(st.hand_poll_secs);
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
    if let Some(reticle) = dwell_reticle(s, p) {
        stage = stage.child(reticle);
    }
    if !inspect {
        return stage;
    }

    // Pins mark faces of the finished part. The stock simulation shows a billet in its place, and
    // they would hang in the air above it. Behind a fan of rays the part is too small to pin.
    if !matches!(s.render_mode(), RenderMode::CamStock | RenderMode::OpticsRf) {
        for marker in pin_markers(s, p) {
            stage = stage.child(marker);
        }
    }
    // While measuring, a click picks an end of the measurement and the pill has the answer.
    if let Some(face) = selected_face(s).filter(|_| !s.caliper_mode) {
        stage = stage.child(face_sheet(s, face, p));
    }
    stage
}

/// Height of one parameter: its label over its slider.
const CELL_H: f32 = 38.0;

/// How the parameters are laid out for one width.
#[derive(Debug, Clone, Copy, PartialEq)]
struct RailPlan {
    per_row: usize,
    cell_w: f32,
    rows: usize,
}

impl RailPlan {
    const ROWS: usize = 2;
    const PAD: f32 = 20.0;
    const GAP: f32 = 22.0;
    const LEAST_W: f32 = 138.0;

    /// At most two rows are ever on screen, so the model keeps its height. A longer list scrolls.
    fn new(count: usize, content_w: f32) -> Self {
        let whole = content_w - Self::PAD * 2.0;
        let fit = ((whole + Self::GAP) / (Self::LEAST_W + Self::GAP)).floor() as usize;
        let rows = count.div_ceil(fit.clamp(1, count.max(1))).max(1);
        // As many rows as it takes, and the parameters spread evenly over them.
        let per_row = count.div_ceil(rows).max(1);
        Self {
            per_row,
            cell_w: (whole - Self::GAP * (per_row - 1) as f32) / per_row as f32,
            rows,
        }
    }

    fn scrolls(self) -> bool {
        self.rows > Self::ROWS
    }
}

/// A short list stands open. A long one starts as a single line and leaves the window to the part.
pub(super) fn params_open(s: &AppState) -> bool {
    const SHORT: usize = 5;
    s.params_expanded
        .unwrap_or(s.doc.params.len() <= SHORT && !s.doc.params.is_empty())
}

/// The parameter tray. Its sliders only preview: the file changes when the agent runs the copied
/// command, or when a person presses `Keep`.
fn params_rail(s: &AppState, p: &Palette, frame: Frame) -> El {
    const ROW_GAP: f32 = 12.0;
    /// How much of a third row shows, so a list that scrolls looks like one.
    const PEEK: f32 = 14.0;

    let params = &s.doc.params;
    let tray = col()
        .key("params_dock")
        .w_full()
        .px(RailPlan::PAD)
        .fill(p.sidebar)
        .child(params_header(s, p, frame));
    if !params_open(s) || params.is_empty() {
        return tray;
    }

    let plan = RailPlan::new(params.len(), frame.content_w());
    let mut cells = col().key("param_cells").w_full().gap(ROW_GAP);
    for start in (0..params.len()).step_by(plan.per_row) {
        let mut line = row().w_full().h(CELL_H).gap(RailPlan::GAP);
        for idx in start..start + plan.per_row {
            line = line.child(if idx < params.len() {
                param_cell(s, idx, plan.cell_w, p)
            } else {
                el().w(0.0).grow(1.0)
            });
        }
        cells = cells.child(line);
    }
    if plan.scrolls() {
        let shown = RailPlan::ROWS as f32;
        cells = cells
            .h(shown * (CELL_H + ROW_GAP) + PEEK)
            .pb(12.0)
            .scroll(ScrollSpec::default())
            .scroll_edge_fade(PEEK);
    } else {
        cells = cells.pb(12.0);
    }
    tray.child(cells)
}

/// The one line that is always there: the way into the tray, and what its values are.
fn params_header(s: &AppState, p: &Palette, frame: Frame) -> El {
    let count = s.doc.params.len();
    if count == 0 {
        return row().h(36.0).items_center().child(
            text("This file declares no bounded parameters")
                .font(META)
                .color(p.text_dim),
        );
    }
    let open = params_open(s);
    let toggle = quiet_button("params_toggle", p)
        .h(24.0)
        .px(8.0)
        .ml(-8.0)
        .gap(6.0)
        .label(if open {
            "Hide parameters"
        } else {
            "Show parameters"
        })
        .on_press(move |st: &mut AppState| st.params_expanded = Some(!open))
        .child(
            text(format!("Parameters · {count}"))
                .font(META_STRONG.features("'tnum' 1"))
                .color(p.text_muted),
        )
        .child(glyph(
            if open {
                Glyph::ChevronUp
            } else {
                Glyph::ChevronDown
            },
            10.0,
            p.text_dim,
        ));
    row()
        .key("params_header")
        .w_full()
        .h(36.0)
        .gap(16.0)
        .items_center()
        .justify_between()
        .child(toggle)
        .child(param_actions(s, p, frame))
}

/// The parameter last touched is the one a turn of the wrist changes. The mouse has it for now.
fn touch_param(s: &mut AppState, name: &str) {
    s.notify_pointer_activity(s.hand_poll_secs);
    if s.hand_focused_param.as_deref() != Some(name) {
        s.hand_focused_param = Some(name.to_string());
    }
}

fn param_cell(s: &AppState, idx: usize, cell_w: f32, p: &Palette) -> El {
    const PAD: f32 = 3.0;
    const GAP: f32 = 8.0;
    const BLEED: f32 = 6.0;

    let spec = &s.doc.params[idx];
    let val = s.param_value(&spec.name);
    let modified = s.is_param_modified(&spec.name);
    let (min_v, max_v) = (spec.min, spec.max);
    let span = (max_v - min_v).max(1e-4);
    let decimals = step_decimals(spec.step);
    let (dec, inc, drag) = (spec.name.clone(), spec.name.clone(), spec.name.clone());
    // Without hand control there is nothing to aim, so the tile looks as it always did.
    let dialed = s.hand_enabled && s.hand_focused_param.as_ref() == Some(&spec.name);

    let value = format!("{val:.decimals$} {}", spec.unit);
    let value_w = value.chars().count() as f32 * MONO.size * MONO_ADVANCE;
    let label = fit_label(&spec.label, META.size, cell_w - PAD * 2.0 - GAP - value_w);
    let hint = match (s.hand_enabled, dialed) {
        (false, _) => "",
        (true, true) => "Twist wrist to dial · ",
        (true, false) => "Press the name to dial by hand · ",
    };
    let mut name = row().min_w(0.0).shrink().child(
        text(label)
            .font(META)
            .color(if modified || dialed {
                p.text
            } else {
                p.text_muted
            })
            .truncate()
            .min_w(0.0)
            .shrink(),
    );
    // A tone behind the tile the wrist is aimed at. It takes no width from the label or the value.
    let mark = dialed.then(|| {
        el().key("param_dial_mark")
            .absolute(-BLEED, -BLEED * 0.5)
            .size(cell_w + BLEED * 2.0, CELL_H + BLEED)
            .radius(p.rounded(1.2))
            .continuous_corners()
            .fill(p.text.alpha(0.07))
    });
    if s.hand_enabled {
        let aim = spec.name.clone();
        name = name
            .key(format!("param_name_{idx}"))
            .on_press(move |st: &mut AppState| {
                if st.hand_focused_param.as_ref() == Some(&aim) {
                    st.hand_focused_param = None;
                } else {
                    touch_param(st, &aim);
                }
            });
    }

    col()
        .key(format!("param_card_{idx}"))
        .grow(1.0)
        .w(0.0)
        .min_w(0.0)
        .gap(4.0)
        .help(format!(
            "{hint}{} ({}): {min_v:.decimals$} to {max_v:.decimals$} {}",
            spec.label, spec.name, spec.unit
        ))
        .children(mark)
        .child(
            row()
                .w_full()
                .px(PAD)
                .items_baseline()
                .justify_between()
                .gap(GAP)
                .child(name)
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
                    move |st| {
                        touch_param(st, &dec);
                        st.step_param(&dec, -1.0);
                    },
                ))
                .child(slider(
                    format!("param_slider_{idx}"),
                    SliderLook {
                        frac: (val - min_v) / span,
                        origin: modified.then_some((spec.value - min_v) / span),
                        fill: if modified { p.accent } else { p.text_dim },
                    },
                    p,
                    move |st, t| {
                        touch_param(st, &drag);
                        st.set_param(&drag, min_v + t * (max_v - min_v));
                    },
                ))
                .child(nudge(
                    format!("param_inc_{idx}"),
                    Glyph::Plus,
                    p,
                    move |st| {
                        touch_param(st, &inc);
                        st.step_param(&inc, 1.0);
                    },
                )),
        )
}

/// A label that fits `budget` points. Its last words name the thing and the first ones qualify
/// it, so qualifiers go first: `5052-H32 sheet thickness` → `Sheet thickness`. With an "of" it is
/// the other way round: `Compression of 2 mm EPDM` → `Compression`.
pub(super) fn fit_label(label: &str, size: f32, budget: f32) -> String {
    if sans_width(label, size) <= budget {
        return label.to_string();
    }
    if let Some((thing, _)) = label.split_once(" of ") {
        return thing.to_string();
    }
    let words: Vec<&str> = label.split_whitespace().collect();
    // Two words stay: `Ø` or `radius` alone names nothing.
    (1..words.len().saturating_sub(1))
        .map(|skip| capitalised(&words[skip..].join(" ")))
        .find(|short| sans_width(short, size) <= budget)
        .unwrap_or_else(|| label.to_string())
}

/// What is being previewed: the one value that moved, or how many did.
pub(super) fn preview_words(s: &AppState) -> (String, String) {
    let moved: Vec<_> = s
        .doc
        .params
        .iter()
        .filter(|spec| s.is_param_modified(&spec.name))
        .collect();
    let short = format!(
        "Preview · {} {}",
        moved.len(),
        plural(moved.len(), "change", "changes")
    );
    let long = match &moved[..] {
        [spec] => {
            let decimals = step_decimals(spec.step);
            format!(
                "Preview · {} {:.decimals$} → {:.decimals$} {}",
                spec.label,
                spec.value,
                s.param_value(&spec.name),
                spec.unit
            )
        }
        _ => format!("{short}, not in the file"),
    };
    (long, short)
}

/// `Copy edit` is the one accent-filled control in the app, and it exists only while there is
/// something to hand over.
fn param_actions(s: &AppState, p: &Palette, frame: Frame) -> El {
    /// The toggle, three buttons and the gaps around them.
    const BESIDE: f32 = 340.0;
    if !s.has_unsaved_edits() {
        let note = if s.source_error.is_some() {
            "Last good values"
        } else if params_open(s) {
            "Preview only · matches the file"
        } else {
            "Matches the file"
        };
        return row()
            .key("param_synced")
            .child(text(note).font(META).color(p.text_dim));
    }
    let (long, short) = preview_words(s);
    let words = if sans_width(&long, META.size) <= frame.content_w() - BESIDE {
        long
    } else {
        short
    };
    let button = |key: &'static str| soft_button(key, p).h(24.0).px(11.0);
    row()
        .key("param_actions")
        .gap(6.0)
        .items_center()
        .child(
            text(words)
                .key("param_preview")
                .font(META_STRONG.features("'tnum' 1"))
                .color(p.accent_ink)
                .mr(8.0),
        )
        .child(
            button("btn_copy_edit")
                .fill(p.accent)
                .hover_brightness(1.06)
                .help("Copy the `parts set` command for your agent to run")
                .on_press(|st: &mut AppState| {
                    st.copy_agent_set_command();
                })
                .child(text("Copy edit").font(META_STRONG).color(p.on_accent)),
        )
        .child(
            button("btn_keep_edits")
                .help("Write these values into the file yourself")
                .on_press(|st: &mut AppState| st.keep_edits())
                .child(text("Keep").font(META_STRONG).color(p.text)),
        )
        .child(
            quiet_button("btn_reset_edits", p)
                .h(24.0)
                .px(9.0)
                .mr(-9.0)
                .help("Back to the values in the file")
                .on_press(|st: &mut AppState| st.reset_edits())
                .child(text("Reset").font(META_STRONG).color(p.text_muted)),
        )
}
