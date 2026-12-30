//! The Try It tab: the test bench beside the model, and the proof audit under both.

use super::code::parse_safety_factor;
use super::controls::{
    Glyph, SliderLook, choice, empty_note, face_path, glyph, hairline, hud, hud_button, list_row,
    measure, nudge, pane_header, quiet, sans_width, segmented, severity_color, severity_glyph,
    slider, soft_button, stat, step_decimals,
};
use super::frontier::{battery_line, life_line, preview_pill};
use super::lifecycle::{feel_row, feel_row_h};
use super::overlays::{caliper_pill, field_readout, readout_pill, solve_pareto_card};
use super::viewport::{tool_stack, viewport_stage};
use super::words::{Reading, capitalised, check_label, face_title, typographic};
use super::{
    BENCH_H, BODY, Frame, LABEL, META, META_NUM, META_STRONG, MONO, MONO_ADVANCE, MONO_SMALL, NOTE,
    POWER_LINE_H, READOUT, SANS_ADVANCE, STAT, TITLE,
};
use crate::multiphysics;
use crate::state::{AppState, PhysicsRule};
use crate::theme::Palette;
use parts_lang::ModelKind;
use parts_proof::{CheckItem, Severity};
use parts_sim::PrintOrientation;
use parts_view::RenderMode;
use rune::{El, ScrollSpec, Shape, canvas_with, col, el, row, text};

/// Judges the simulated margins against `target`. The engine only fails below its own floor, so
/// a part that holds but misses the declared margin is a warning rather than a pass.
pub(super) fn sim_severity(s: &AppState, target: f32) -> Severity {
    if !s.sim.passed {
        Severity::Fail
    } else if s.sim.safety_factor_z.min(s.sim.safety_factor_xy) < target {
        Severity::Warn
    } else {
        Severity::Pass
    }
}

/// The safety factor the file asks for, or two where it names none.
pub(super) fn sim_target(s: &AppState) -> f32 {
    s.doc
        .must_rules
        .iter()
        .find_map(|rule| parse_safety_factor(&rule.raw))
        .unwrap_or(2.0)
}

pub(super) fn try_it_tab(s: &AppState, p: &Palette, frame: Frame) -> El {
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
                                .children(preview_pill(s, p))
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

/// The solves that take a moment, each behind its own button, and the joint's play button where
/// the model has one.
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
                    "Close the result"
                } else {
                    "Find the lightest parameter values that still pass every rule"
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

/// The one word on the bench, judged on the same numbers the bench shows: the solved stress field
/// when there is one, the beam estimate until then.
pub(super) fn bench_verdict(s: &AppState, target: f32) -> (&'static str, Severity) {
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
    if s.v6_drag_pending() {
        // Every figure here still belongs to the solid before the drag.
        ("Previewing", Severity::Warn)
    } else if s.sim.swept_collision {
        ("Collision", Severity::Fail)
    } else if !holds {
        ("Overloaded", Severity::Fail)
    } else if s.try_it_suite.as_ref().is_some_and(|suite| !suite.passed) {
        ("Motion fails", Severity::Fail)
    } else if physics == Some(Severity::Fail) {
        ("Misses a rule", Severity::Fail)
    } else if power_reading(s).is_some_and(|power| power.severity == Severity::Fail) {
        ("Power fails", Severity::Fail)
    } else if margin < target {
        ("Below target", Severity::Warn)
    } else if physics == Some(Severity::Warn) {
        ("Near a limit", Severity::Warn)
    } else {
        ("Within limits", Severity::Pass)
    }
}

fn test_bench(s: &AppState, p: &Palette, frame: Frame) -> El {
    let target = sim_target(s);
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
        .child(text("Strength").font(TITLE).color(p.text))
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

    let stat_w = if frame.compact { 74.0 } else { 88.0 };
    let critical_w = frame.bench_w() - 2.0 * frame.summary_pad() - 2.0 * (stat_w + 12.0);
    let mut critical_tile = quiet(col().key("crit_face_tile"), p)
        .w(0.0)
        .grow(1.0)
        .gap(3.0)
        .child(text("Critical face").font(META).color(p.text_dim))
        // Sits on the baseline of the two figures beside it.
        .child(
            match face_title(&critical, s) {
                "" => text("None").font(META).color(p.text_dim),
                // A long name breaks after its part, never inside a face index.
                name if name.chars().count() as f32 * MONO_SMALL.size * MONO_ADVANCE
                    > critical_w =>
                {
                    face_path(&name.replacen('.', ".\n", 1), p).wrap_anywhere()
                }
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

    col()
        .key("try_bench_pane")
        .h_full()
        .min_h(0.0)
        .fill(p.sidebar)
        .scroll(ScrollSpec::default())
        .scroll_edge_fade(18.0)
        .px(frame.summary_pad())
        .pt(frame.bench_pad())
        .pb(frame.bench_pad())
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
    let heated = multiphysics::doc_has_thermal_source(&s.doc);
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
        .child(text("Physics").font(TITLE).color(p.text))
        .child(
            segmented("try_field_toggle", p)
                .child(field(
                    "btn_try_fea_stress",
                    "Stress",
                    "Colour the model by von Mises stress (F)",
                    RenderMode::FeaStress,
                ))
                .children(heated.then(|| {
                    field(
                        "try_field_thermal",
                        "Thermal",
                        "Colour the model by temperature",
                        RenderMode::Thermal,
                    )
                }))
                .children(heated.then(|| {
                    field(
                        "try_field_flow",
                        "Flow",
                        "Colour the model by air speed",
                        RenderMode::FlowVelocity,
                    )
                }))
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
        .children(power_line(s, p, frame))
        .children(battery_line(s).map(|line| line.view(p, frame)))
        .children(life_line(s).map(|line| line.view(p, frame)))
        .children(top_lever(s, p, frame))
        .children(feel_row(s, p, frame))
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
        strip.gap(if frame.short() { 18.0 } else { 28.0 })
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

/// The electrical budget in a few facts, the one a short bench gives up last coming first.
pub(super) struct PowerReading {
    pub(super) severity: Severity,
    pub(super) facts: Vec<String>,
    help: String,
}

/// Only for a file that declares a circuit or carries a board. A bracket has no bus voltage.
pub(super) fn power_reading(s: &AppState) -> Option<PowerReading> {
    let declared = s.v4_declarations().circuit.is_some();
    if !declared && s.doc.boards.is_empty() {
        return None;
    }
    let Some(report) = s.v4_circuit_report() else {
        // A board alone asks for nothing. A declared circuit is owed an answer.
        return declared.then(|| PowerReading {
            severity: Severity::Warn,
            facts: vec!["Not solved".to_string()],
            help: s.v4_circuit_error().unwrap_or_default().to_string(),
        });
    };
    let code = ["#AMPACITY!", "#POWER!"]
        .into_iter()
        .find(|code| report.diagnostics.iter().any(|note| note.contains(code)));
    // The supply wires are the ones whose current the report holds against a limit.
    let wires = report
        .ampacity
        .iter()
        .filter_map(|wire| report.peak.branches.get(&wire.name));
    let (drop_v, heat_w) = wires.fold((0.0_f64, 0.0_f64), |(drop, heat), branch| {
        (drop.max(branch.drop_v.abs()), heat + branch.heat_w)
    });
    let mut facts: Vec<String> = code.map(str::to_string).into_iter().collect();
    facts.push(format!("{:.1} V", report.bus_v));
    facts.push(format!("{:.0} min", report.nominal_minutes));
    if !report.ampacity.is_empty() {
        facts.push(if drop_v < 0.1 {
            format!("{:.0} mV drop", drop_v * 1000.0)
        } else {
            format!("{drop_v:.2} V drop")
        });
        facts.push(format!("{heat_w:.2} W"));
    }
    let mut help = format!(
        "Bus voltage at {:.1} A, run time at 40% duty, then the voltage lost and the heat made in \
         the supply wire",
        report.peak_current_a
    );
    for note in &report.diagnostics {
        help += &format!(". {}", typographic(note));
    }
    Some(PowerReading {
        severity: if code.is_some() {
            Severity::Fail
        } else {
            Severity::Pass
        },
        facts,
        help,
    })
}

fn power_line(s: &AppState, p: &Palette, frame: Frame) -> Option<El> {
    let PowerReading {
        severity,
        mut facts,
        help,
    } = power_reading(s)?;
    let room = frame.bench_w() - 2.0 * frame.summary_pad();
    let label = if frame.compact {
        "Power"
    } else {
        "Power & circuit"
    };
    let budget = room - sans_width(label, META.size) - 12.0;
    let width = |facts: &[String]| {
        facts.join(" · ").chars().count() as f32 * MONO_SMALL.size * MONO_ADVANCE
    };
    while facts.len() > 1 && width(&facts) > budget {
        facts.pop();
    }
    Some(
        row()
            .key("try_power_line")
            .w_full()
            .gap(8.0)
            .items_baseline()
            .justify_between()
            .help(help)
            .child(text(label).font(META).color(p.text_dim))
            .child(
                text(facts.join(" · "))
                    .font(MONO_SMALL)
                    .color(match severity {
                        Severity::Pass => p.text,
                        severity => severity_color(severity, p),
                    }),
            ),
    )
}

/// The parameter that buys the most margin per gram, and the step that would try it.
fn top_lever(s: &AppState, p: &Palette, frame: Frame) -> Option<El> {
    let report = s.gradients_report.as_ref()?;
    let best = report.best_pareto_param.as_ref()?;
    let lever = report.gradients.iter().find(|g| g.param_name == *best)?;
    // A lever that moves nothing is not one.
    if lever.d_sf_dp.abs() < 0.005 {
        return None;
    }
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
        "Motion {passed} of {} pass · tips at {:.0}°",
        suite.assertions.len(),
        suite.tipping.critical_tilt_deg
    );
    let snap = suite.snap_fit.as_ref();
    if let Some(snap) = snap.filter(|_| !frame.compact) {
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
                    text(detail)
                        .font(NOTE)
                        .wrap()
                        .color(if alone { p.text_muted } else { p.text_dim })
                        .help(snap.map_or_else(
                            || "Motion checks passed, and how far it leans before it falls".into(),
                            |snap| format!("The snap strains to {:.1}%", snap.max_strain_pct),
                        )),
                ),
            )
            .child(
                soft_button("btn_xpbd_step", p)
                    .h(22.0)
                    .px(8.0)
                    .help("Advance the motion run by one frame")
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
    // The bench above only grows for a model that has these to report.
    let extra_lines = usize::from(power_reading(s).is_some())
        + usize::from(battery_line(s).is_some())
        + usize::from(life_line(s).is_some());
    let extra = extra_lines as f32 * POWER_LINE_H + feel_row_h(s, frame);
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
