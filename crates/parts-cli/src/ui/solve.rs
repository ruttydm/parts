//! The autonomous solver's result: the winner, the trade-offs it beat, and what to do with it.

use super::controls::{Glyph, floating_solid, glyph, quiet_button, severity_glyph, soft_button};
use super::{LABEL, META, META_NUM, META_STRONG, MONO_SMALL};
use crate::state::AppState;
use crate::theme::{Palette, blend};
use parts_proof::Severity;
use rune::{Color, El, Shape, TextStyle, canvas, col, el, row, text};

/// Previews the winner and hands its command to the agent; the file stays as it is.
fn copy_best_solve(s: &mut AppState) {
    let Some(best) = s.solve_report.as_ref().map(|r| r.best_param_map.clone()) else {
        return;
    };
    for (name, value) in best {
        s.overrides.insert(name, value);
    }
    s.rebuild_geometry();
    s.copy_agent_set_command();
}

/// What the solver found, under the button that started it. Narrow and low, because the model it
/// is about stands right behind it.
pub(super) fn solve_pareto_card(s: &AppState, p: &Palette) -> Option<El> {
    const W: f32 = 284.0;
    const PAD: f32 = 12.0;
    const PLOT_H: f32 = 72.0;
    let rep = s.solve_report.as_ref()?;
    let sev = if rep.converged {
        Severity::Pass
    } else {
        Severity::Warn
    };
    let inner = W - PAD * 2.0;

    let rules = &rep.best.constraints;
    let passed = rules.iter().filter(|c| c.passed).count();
    let mut tally = format!("{passed}/{} rules", rules.len());
    if rep.constraints_fixed > 0 {
        tally += &format!(" · {} fixed", rep.constraints_fixed);
    }
    let outcome = format!(
        "{} · Mass {}",
        if rep.converged {
            "Converged"
        } else {
            "Best effort"
        },
        signed_percent(rep.mass_delta_pct)
    );

    let header = row()
        .w_full()
        .gap(6.0)
        .items_center()
        .child(severity_glyph(sev, 12.0, p))
        .child(
            text("Best design found")
                .font(LABEL)
                .color(p.text)
                .grow(1.0),
        )
        .child(
            text(format!("{} evals", rep.evaluations_used))
                .font(META_NUM)
                .color(p.text_muted),
        )
        .child(
            quiet_button("btn_solve_dismiss", p)
                .size(20.0, 20.0)
                .center()
                .label("Close solve")
                .help("Close, and leave the parameters as they are")
                .on_press(|st: &mut AppState| st.solve_report = None)
                .child(glyph(Glyph::Close, 11.0, p.text_dim)),
        );
    let result = row()
        .w_full()
        .flex_wrap()
        .gaps(2.0, 8.0)
        .items_baseline()
        .justify_between()
        .child(
            text(outcome)
                .font(META_STRONG.features("'tnum' 1"))
                .color(p.text),
        )
        .child(text(tally).font(META_NUM).color(p.text_muted));
    let keep = row()
        .w_full()
        .items_center()
        .justify_between()
        .child(
            text(format!(
                "{:.1} g · SF {:.2}×",
                rep.best.mass_g, rep.best.min_sf
            ))
            .font(MONO_SMALL)
            .color(p.text),
        )
        .child(
            row()
                .gap(6.0)
                .child(
                    soft_button("btn_solve_copy_edit", p)
                        .h(24.0)
                        .px(9.0)
                        .fill(p.accent)
                        .hover_brightness(1.06)
                        .help("Preview the winning values and copy the command for your agent")
                        .on_press(copy_best_solve)
                        .child(text("Copy edit").font(META_STRONG).color(p.on_accent)),
                )
                .child(
                    soft_button("btn_solve_keep_best", p)
                        .h(24.0)
                        .px(9.0)
                        .fill(p.on_panel())
                        .help("Write the winning values into the file yourself")
                        .on_press(AppState::keep_best_solve)
                        .child(text("Keep").font(META_STRONG).color(p.text)),
                ),
        );

    let card = col()
        .key("solve_pareto_card")
        .w(W)
        .px(PAD)
        .pt(7.0)
        .pb(9.0)
        .gap(7.0)
        .radius(p.rounded(1.6))
        .child(col().w_full().gap(3.0).child(header).child(result))
        .child(pareto_plot(rep, inner, PLOT_H, p))
        .child(winning_params(rep, inner, p))
        .child(keep);
    Some(floating_solid(card, p))
}

/// `−22.3%`, with a real minus sign.
fn signed_percent(value: f32) -> String {
    format!("{value:+.1}%").replace('-', "−")
}

/// The winning values as small tags that wrap, so every name stays whole. What the solver moved
/// comes first; a long model keeps its tail in the tooltip.
fn winning_params(rep: &parts_sim::SolveReport, room: f32, p: &Palette) -> El {
    const SHOWN: usize = 6;
    let mut won: Vec<(&str, f32, bool)> = rep
        .best_param_map
        .iter()
        .enumerate()
        .map(|(idx, (name, value))| {
            let before = rep.initial.params.get(idx);
            let moved = before.is_none_or(|was| (was - value).abs() > 5e-3);
            (name.as_str(), *value, moved)
        })
        .collect();
    won.sort_by_key(|&(_, _, moved)| !moved);

    let tag = || {
        row()
            .h(18.0)
            .px(6.0)
            .gap(5.0)
            .items_center()
            .max_w(room)
            .radius(p.rounded(0.7))
            .border(1.0, p.border_strong)
    };
    let mut tags = row()
        .key("solve_params")
        .w_full()
        .flex_wrap()
        .gaps(4.0, 4.0);
    for &(name, value, moved) in won.iter().take(SHOWN) {
        tags = tags.child(
            tag()
                .help(if moved {
                    "Changed by the solver"
                } else {
                    "Unchanged"
                })
                .child(text(name).font(MONO_SMALL).color(p.text_muted))
                .child(text(short_figure(value)).font(MONO_SMALL).color(if moved {
                    p.text
                } else {
                    p.text_muted
                })),
        );
    }
    if won.len() > SHOWN {
        let rest: Vec<String> = won[SHOWN..]
            .iter()
            .map(|(name, value, _)| format!("{name} {}", short_figure(*value)))
            .collect();
        tags = tags.child(
            tag().help(rest.join(", ")).child(
                text(format!("+{} more", rest.len()))
                    .font(META)
                    .color(p.text_muted),
            ),
        );
    }
    tags
}

/// Two decimals at most, and none that say nothing: `22.32`, `6.4`, `55`.
fn short_figure(value: f32) -> String {
    let figure = format!("{value:.2}");
    figure
        .trim_end_matches('0')
        .trim_end_matches('.')
        .to_string()
}

/// Mass against the lowest safety factor: the file as it stands, the front, and the winner.
fn pareto_plot(rep: &parts_sim::SolveReport, w: f32, h: f32, p: &Palette) -> El {
    const PAD_X: f32 = 10.0;
    const PAD_T: f32 = 9.0;
    // The strip under the axis holds its caption.
    const PAD_B: f32 = 18.0;
    const CAPTION: TextStyle = TextStyle::new(10.0, 400.0).features("'tnum' 1");

    let front = &rep.pareto_frontier;
    let ends = [&rep.initial, &rep.best].map(|e| (e.mass_g, e.min_sf));
    let points = || {
        let front = front.iter().map(|pt| (pt.mass_g, pt.min_sf));
        front.chain(ends)
    };
    let span = |values: &mut dyn Iterator<Item = f32>| {
        values.fold((f32::MAX, f32::MIN), |(lo, hi), v| (lo.min(v), hi.max(v)))
    };
    let (light, heavy) = span(&mut points().map(|(mass, _)| mass));
    let (weak, strong) = span(&mut points().map(|(_, sf)| sf));
    let (left, right, base) = (PAD_X, w - PAD_X, h - PAD_B);
    // Marks keep clear of the axes they are read against.
    let (x0, x1, y0, y1) = (left + 7.0, right - 5.0, base - 7.0, PAD_T + 1.0);
    let at = |(mass, sf): (f32, f32)| {
        let across = ((mass - light) / (heavy - light).max(0.5)).clamp(0.0, 1.0);
        let up = ((sf - weak) / (strong - weak).max(0.2)).clamp(0.0, 1.0);
        [x0 + across * (x1 - x0), y0 - up * (y0 - y1)]
    };
    let dot = |shape: Shape, [x, y]: [f32; 2], r: f32, ink: Color| {
        shape.rounded_rect([x - r, y - r, r * 2.0, r * 2.0], r, ink)
    };

    let ground = blend(p.bg, p.panel, 0.55);
    let mut shape = Shape::new().stroke(
        vec![[left, PAD_T], [left, base], [right, base]],
        1.0,
        p.border_strong,
    );
    let line: Vec<[f32; 2]> = front.iter().map(|pt| at((pt.mass_g, pt.min_sf))).collect();
    if line.len() >= 2 {
        shape = shape.stroke(line.clone(), 1.5, p.pass);
    }
    let [x, y] = at(ends[0]);
    shape = shape.rounded_rect([x - 3.0, y - 3.0, 6.0, 6.0], 1.5, p.text_dim);
    for point in line {
        shape = dot(shape, point, 2.5, p.pass);
    }
    // A ring of the ground lifts the winner off the line it sits on.
    let winner = at(ends[1]);
    shape = dot(dot(shape, winner, 5.5, ground), winner, 4.0, p.accent);

    let caption = |words: String| text(words).font(CAPTION).color(p.text_dim);
    el().key("solve_plot")
        .w(w)
        .h(h)
        .radius(p.rounded(0.8))
        .fill(ground)
        .border(1.0, p.border)
        .help(format!(
            "{} trade-offs no other design beats. Large dot: the winner. Square: the file as it was",
            front.len()
        ))
        .child(canvas(shape.view_box(w, h)).size(w, h))
        // Light and strong at once is the corner no design reaches, so the caption is safe there.
        .child(caption("Min SF".to_string()).absolute(left + 5.0, 3.0))
        .child(
            row()
                .absolute(left, h - 15.0)
                .w(right - left)
                .justify_between()
                .child(caption(format!("{light:.1}")))
                .child(caption("Mass (g)".to_string()))
                .child(caption(format!("{heavy:.1}"))),
        )
}
