//! The build plate: one sliced layer drawn to scale, with a lens on its finest detail.

use super::controls::{SliderLook, face_path, measure, quiet_button, slider, soft_button};
use super::words::plural;
use super::{BODY, META, META_NUM, META_STRONG, MONO_ADVANCE, MONO_SMALL, SANS_ADVANCE, STAT};
use crate::state::AppState;
use crate::theme::{Palette, ToolpathInks, blend};
use parts_fab::{
    BedExclusionZone, LayerToolpath, PlatePlacement, SliceSegment, ToolpathKind, ToolpathMove,
};
use parts_geom::{Aabb, PartKind};
use rune::{
    Color, El, FillRule, LineCap, LineJoin, Path, Shape, StrokeStyle, canvas, col, el, row, text,
};
use std::collections::HashMap;

pub(super) fn plate_pane(s: &AppState, p: &Palette, width: f32, height: f32) -> El {
    const AXIS: f32 = 30.0;
    const PAD: f32 = 20.0;
    const LEGEND_H: f32 = 26.0;
    let layer = s.plate_layer();
    let total = layer.total;
    // Header, legend, axis labels and scrubber take their share; the plate keeps the rest, square.
    let size = (width - PAD * 2.0 - AXIS)
        .min(height - 48.0 - LEGEND_H - 24.0 - 68.0 - 12.0)
        .max(180.0)
        .floor();
    let [plate_w, plate_h] = s.fab.plate_mm;

    let header = row()
        .w_full()
        .h(48.0)
        .pl(PAD)
        .pr(PAD)
        .items_center()
        .justify_between()
        .child(
            row()
                .gap(12.0)
                .items_baseline()
                .child(measure(&format!("{:.2}", layer.z_mm), "mm", STAT, p))
                .child(
                    text(format!("Layer {} of {total}", layer.index + 1))
                        .font(BODY)
                        .color(p.text_muted),
                ),
        )
        .child(text(layer_figures(s)).font(META).color(p.text_dim));

    let tick = |v: f32| text(format!("{v:.0}")).font(META_NUM).color(p.text_dim);
    let y_axis = el()
        .w(AXIS)
        .h(size)
        .child(tick(plate_h).pin(None, Some(-1.0), Some(8.0), None))
        .child(tick(plate_h * 0.5).pin(None, Some(size * 0.5 - 7.0), Some(8.0), None));
    let x_axis = el()
        .w(size)
        .h(20.0)
        .ml(AXIS)
        .child(tick(0.0).absolute(0.0, 6.0))
        .child(
            row()
                .pin(Some(0.0), Some(6.0), Some(0.0), None)
                .justify_center()
                .child(tick(plate_w * 0.5)),
        )
        .child(
            text(format!("{plate_w:.0} mm"))
                .font(META)
                .color(p.text_dim)
                .pin(None, Some(6.0), Some(0.0), None),
        );

    let plate = el()
        .key("build_plate")
        .size(size, size)
        .radius(p.rounded(1.0))
        .fill(blend(p.bg, p.panel, if p.is_dark { 0.55 } else { 0.8 }))
        .border(1.0, p.border_strong)
        .child(canvas(plate_shape(s, size, p)).size(size, size))
        .children(finished_parts(s, size, p))
        .children(loupe(s, size, p));

    let scrub = |key: &'static str, label: &'static str, delta: isize| {
        quiet_button(key, p)
            .h(24.0)
            .w(34.0)
            .center()
            .on_press(move |st: &mut AppState| st.step_layer(delta))
            .child(text(label).font(META_STRONG).color(p.text_muted))
    };
    let scrubber = row()
        .key("layer_scrubber")
        .w_full()
        .h(56.0)
        .pl(PAD)
        .pr(PAD)
        .gap(2.0)
        .items_center()
        .child(scrub("layer_dec_10", "−10", -10))
        .child(scrub("layer_dec_1", "−1", -1))
        .child(row().grow(1.0).min_w(0.0).px(6.0).child(slider(
            "layer_scrubber_track".to_string(),
            SliderLook {
                frac: (layer.index as f32 + 0.5) / total as f32,
                origin: None,
                fill: p.text_muted,
            },
            p,
            AppState::set_layer_frac,
        )))
        .child(scrub("layer_inc_1", "+1", 1))
        .child(scrub("layer_inc_10", "+10", 10))
        .child(
            soft_button("btn_z_section_3d", p)
                .ml(10.0)
                .px(12.0)
                .help("Open this layer as a Z section in the View tab")
                .on_press(AppState::preview_layer_in_3d)
                .child(text("View in 3D").font(META_STRONG).color(p.text)),
        );

    col()
        .key("build_plate_pane")
        .h_full()
        .min_h(0.0)
        .child(header)
        .child(
            col().grow(1.0).min_h(0.0).w_full().center().child(
                col()
                    .child(if size >= 420.0 {
                        toolpath_legend(s, p, true).w(size).min_h(LEGEND_H).ml(AXIS)
                    } else {
                        // Not enough plate to line up with: borrow the width of the axis.
                        toolpath_legend(s, p, false)
                            .w(size + AXIS)
                            .min_h(LEGEND_H)
                            .pb(4.0)
                    })
                    .child(row().child(y_axis).child(plate))
                    .child(x_axis),
            ),
        )
        .child(scrubber)
}

/// What this layer amounts to: `10 contours, 14 s`.
fn layer_figures(s: &AppState) -> String {
    let assembled = &s.fab.active_layer;
    let Some(tp) = &s.layer_toolpath else {
        let count = assembled.contour_count;
        return format!("{count} {}", plural(count, "contour", "contours"));
    };
    // Every closed contour starts at one seam.
    let count = tp.seams.len();
    let secs = tp.est_seconds.round().max(1.0) as u32;
    let time = if secs < 60 {
        format!("{secs} s")
    } else {
        format!("{} min {} s", secs / 60, secs % 60)
    };
    let mut figures = format!("{count} {}, {time}", plural(count, "contour", "contours"));
    // Overhangs are found on the assembled model, so they only speak for a plate layer at the
    // same height.
    if assembled.overhang_segments > 0 && (assembled.z_mm - tp.z_mm).abs() < 0.01 {
        figures.push_str(", overhanging");
    }
    figures
}

/// Which colour is which, in the order a layer is read: walls, fill, then the marks. A kind this
/// layer does not use keeps its place as an open ring, so nothing jumps while scrubbing.
fn toolpath_legend(s: &AppState, p: &Palette, roomy: bool) -> El {
    let inks = p.toolpath_inks();
    let has = |kind: ToolpathKind| {
        s.layer_toolpath
            .as_ref()
            .is_some_and(|tp| tp.moves.iter().any(|m| m.kind == kind))
    };
    let dot = |ink: Color, on: bool| {
        let dot = el().size(7.0, 7.0).radius(3.5);
        if on {
            dot.fill(ink)
        } else {
            dot.border(1.0, ink)
        }
    };
    let entry = |label: &'static str, mark: El, on: bool| {
        row()
            .key(format!("legend_{label}"))
            .gap(6.0)
            .items_center()
            .child(mark)
            .child(
                text(label)
                    .font(META)
                    .color(if on { p.text_muted } else { p.text_dim }),
            )
            .help(if on {
                format!("{label} on this layer")
            } else {
                format!("{label}: none on this layer")
            })
    };
    let kind = |label: &'static str, ink: Color, kind: ToolpathKind| {
        entry(label, dot(ink, has(kind)), has(kind))
    };

    let seams = s
        .layer_toolpath
        .as_ref()
        .is_some_and(|tp| !tp.seams.is_empty());
    let seam = canvas(seam_dot(Shape::new(), [4.5, 4.5], 4.0, p.accent, p).view_box(9.0, 9.0));
    let zone =
        canvas(exclusion_hatch(Shape::new(), [0.5, 0.5, 8.0, 8.0], 4.0, p).view_box(9.0, 9.0));

    // Closer together when more than one optional kind is on, so the plate below keeps its place.
    let optional = [
        s.gcode_show_travel,
        s.fea_reinforce_enabled,
        s.mouse_ears_enabled,
    ];
    let full = optional.into_iter().filter(|on| *on).count() > 1;
    let mut legend = row()
        .key("toolpath_legend")
        .flex_wrap()
        .items_center()
        .gaps(3.0, if roomy && !full { 14.0 } else { 9.0 })
        .child(kind("Outer", inks.outer, ToolpathKind::OuterPerimeter))
        .child(kind("G2/G3 arc", inks.arc, ToolpathKind::AnalyticBoreArc))
        .child(kind("Inner", inks.inner, ToolpathKind::InnerPerimeter))
        .child(kind("Infill", inks.infill, ToolpathKind::Infill));
    if has(ToolpathKind::Support) {
        legend = legend.child(kind("Support", inks.support, ToolpathKind::Support));
    }
    if s.fea_reinforce_enabled {
        let on = s
            .layer_toolpath
            .as_ref()
            .is_some_and(|tp| tp.moves.iter().any(|m| m.reinforced));
        legend = legend.child(entry("Reinforced", dot(inks.reinforced, on), on));
    }
    if s.gcode_show_travel {
        legend = legend.child(kind("Travel", inks.travel, ToolpathKind::Travel));
    }
    if s.mouse_ears_enabled && !s.mouse_ear_disks.is_empty() {
        let on = s
            .layer_toolpath
            .as_ref()
            .is_some_and(|tp| tp.layer_index == 0);
        let (fill, ring) = mouse_ear_inks(on, p);
        let mark = ear_disc(Shape::new(), [4.5, 4.5], 3.8, fill, ring).view_box(9.0, 9.0);
        legend = legend.child(
            entry("Mouse ear", canvas(mark).size(9.0, 9.0), on)
                .help("Brim discs on the first layer, there to keep the corners down"),
        );
    }
    legend
        .child(entry("Seam", seam.size(9.0, 9.0), seams))
        .child(entry("Exclusion", zone.size(9.0, 9.0), true))
}

/// The printed footprint: what the slicer would centre on the plate.
fn printed_bounds(s: &AppState) -> Aabb {
    let mut bounds = Aabb::EMPTY;
    for part in &s.mesh.parts {
        if matches!(part.kind, PartKind::Printed) {
            bounds.include_aabb(part.bounds);
        }
    }
    if bounds.is_valid() {
        bounds
    } else {
        s.mesh.bounds
    }
}

/// Millimetres to points inside a square viewport (Y up).
#[derive(Clone, Copy)]
struct PlateMap {
    center: [f32; 2],
    origin: [f32; 2],
    scale: f32,
}

impl PlateMap {
    /// The whole build plate, drawn `size` points wide.
    fn of_bed(size: f32, plate_mm: [f32; 2]) -> Self {
        Self {
            center: [0.0, 0.0],
            origin: [0.0, size],
            scale: size / plate_mm[0].max(1.0),
        }
    }

    fn at(self, [x, y]: [f32; 2]) -> [f32; 2] {
        [
            self.origin[0] + (x - self.center[0]) * self.scale,
            self.origin[1] - (y - self.center[1]) * self.scale,
        ]
    }

    /// The footprint rectangle as `[x, y, w, h]`.
    fn rect(self, bounds: &Aabb) -> [f32; 4] {
        self.span([bounds.min.x, bounds.min.y, bounds.max.x, bounds.max.y])
    }

    /// A box given as `[min_x, min_y, max_x, max_y]`, as `[x, y, w, h]` on screen.
    fn span(self, [min_x, min_y, max_x, max_y]: [f32; 4]) -> [f32; 4] {
        let [x0, y1] = self.at([min_x, min_y]);
        let [x1, y0] = self.at([max_x, max_y]);
        [x0, y0, x1 - x0, y1 - y0]
    }
}

pub(super) fn plate_shape(s: &AppState, size: f32, p: &Palette) -> Shape {
    let [plate_w, plate_h] = s.fab.plate_mm;
    let (sx, sy) = (size / plate_w.max(1.0), size / plate_h.max(1.0));
    let fine = p.text.alpha(if p.is_dark { 0.035 } else { 0.045 });
    let coarse = p.text.alpha(if p.is_dark { 0.10 } else { 0.12 });
    let mut shape = Shape::new();

    let mut mm = 10.0;
    while mm < plate_w.max(plate_h) {
        let ink = if (mm % 50.0_f32).abs() < 0.1 {
            coarse
        } else {
            fine
        };
        // Snap to pixel centres so every grid line has the same weight.
        let (x, y) = ((mm * sx).floor() + 0.5, (size - mm * sy).floor() + 0.5);
        if mm < plate_w {
            shape = shape.line([x, 0.0], [x, size], 1.0, LineCap::Butt, ink);
        }
        if mm < plate_h {
            shape = shape.line([0.0, y], [size, y], 1.0, LineCap::Butt, ink);
        }
        mm += 10.0;
    }

    // Bed exclusion zones (Bambu P1S front-left filament cutter & rear purge chute)
    let exclusions: &[BedExclusionZone] = s
        .plate_layout
        .as_ref()
        .map(|pl| pl.exclusion_zones.as_slice())
        .unwrap_or(&s.slice_options.exclusion_zones);
    shape = draw_exclusion_zones(shape, exclusions, size, sx, sy, p);

    if let Some(tp) = &s.layer_toolpath {
        let bed_map = PlateMap::of_bed(size, s.fab.plate_mm);
        shape = draw_mouse_ears(shape, s, tp, bed_map, p);
        // One outline per part: solid enough while it prints, faint once this layer is above it.
        let fits = s.plate_layout.as_ref().is_none_or(|plate| plate.fits);
        for placed in s.plate_layout.iter().flat_map(|plate| &plate.placements) {
            let ink = if !fits {
                p.fail
            } else if is_finished(s, tp, placed) {
                p.text_dim.alpha(0.55)
            } else {
                p.text_muted
            };
            let [x, y, w, h] = bed_map.span(placed.bounds_xy);
            shape = dashed_rect(shape, [x - 4.0, y - 4.0, w + 8.0, h + 8.0], ink);
        }
        return draw_toolpath_moves(shape, tp, bed_map, s.gcode_show_travel, None, p);
    }

    let bounds = printed_bounds(s);
    if !bounds.is_valid() {
        return shape;
    }
    let map = PlateMap {
        center: [bounds.center().x, bounds.center().y],
        origin: [size * 0.5, size * 0.5],
        scale: sx,
    };
    let [x, y, w, h] = map.rect(&bounds);
    let foot_ink = if s.fab.fits_plate {
        p.text_muted
    } else {
        p.fail
    };
    shape = dashed_rect(shape, [x - 4.0, y - 4.0, w + 8.0, h + 8.0], foot_ink);
    contours(shape, &s.fab.active_layer.segments, map, 1.4, p)
}

/// The brim discs that hold the corners down. They are one layer thick: inked on the first layer,
/// and a faint footprint on every layer above it.
fn draw_mouse_ears(
    mut shape: Shape,
    s: &AppState,
    tp: &LayerToolpath,
    map: PlateMap,
    p: &Palette,
) -> Shape {
    let (fill, ring) = mouse_ear_inks(tp.layer_index == 0, p);
    for ear in s.mouse_ear_disks.iter().filter(|_| s.mouse_ears_enabled) {
        shape = ear_disc(
            shape,
            map.at(ear.center_xy),
            ear.radius_mm * map.scale,
            fill,
            ring,
        );
    }
    shape
}

fn mouse_ear_inks(printing: bool, p: &Palette) -> (Color, Color) {
    if printing {
        let ink = p.toolpath_inks().outer;
        (ink.alpha(0.24), ink)
    } else {
        (p.text.alpha(0.07), p.text_muted.alpha(0.75))
    }
}

fn ear_disc(shape: Shape, [x, y]: [f32; 2], r: f32, fill: Color, ring: Color) -> Shape {
    const SIDES: usize = 40;
    let edge = (0..SIDES)
        .map(|k| {
            let (sin, cos) = (k as f32 / SIDES as f32 * std::f32::consts::TAU).sin_cos();
            [x + r * cos, y + r * sin]
        })
        .collect::<Vec<_>>();
    shape
        .rounded_rect([x - r, y - r, r * 2.0, r * 2.0], r, fill)
        .stroke_styled(edge, true, 1.0, StrokeStyle::new(), ring)
}

fn draw_exclusion_zones(
    mut shape: Shape,
    zones: &[BedExclusionZone],
    size: f32,
    sx: f32,
    sy: f32,
    p: &Palette,
) -> Shape {
    for ez in zones {
        let x0 = (ez.min_xy[0] * sx).clamp(0.0, size);
        let x1 = (ez.max_xy[0] * sx).clamp(0.0, size);
        let y0 = (size - ez.max_xy[1] * sy).clamp(0.0, size);
        let y1 = (size - ez.min_xy[1] * sy).clamp(0.0, size);
        let w = x1 - x0;
        let h = y1 - y0;
        if w < 1.0 || h < 1.0 {
            continue;
        }
        shape = exclusion_hatch(shape, [x0, y0, w, h], 8.0, p);
    }
    shape
}

/// No-go area: a faint red ground under 45° hatching. The legend draws the same thing small.
fn exclusion_hatch(mut shape: Shape, [x0, y0, w, h]: [f32; 4], step: f32, p: &Palette) -> Shape {
    let fill = p.fail.alpha(if p.is_dark { 0.13 } else { 0.09 });
    let hatch = p.fail.alpha(if p.is_dark { 0.24 } else { 0.20 });
    let border = p.fail.alpha(if p.is_dark { 0.38 } else { 0.34 });
    let (x1, y1) = (x0 + w, y0 + h);
    shape = shape.rect([x0, y0, w, h], fill);
    let mut d = -h;
    while d < w {
        let ax = (x0 + d).max(x0);
        let ay = y0 + (ax - (x0 + d));
        let bx = (x0 + d + h).min(x1);
        let by = y0 + (bx - (x0 + d));
        if (bx - ax).hypot(by - ay) > 1.5 {
            shape = shape.line([ax, ay], [bx, by], 0.85, LineCap::Butt, hatch);
        }
        d += step;
    }
    shape.stroke_styled(
        vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]],
        true,
        0.9,
        StrokeStyle::new().with_cap(LineCap::Butt),
        border,
    )
}

/// Whether the layer on screen is above the top of this part.
fn is_finished(s: &AppState, tp: &LayerToolpath, placed: &PlatePlacement) -> bool {
    tp.z_mm > s.part_height_mm(placed.part_id)
}

/// An empty outline looks like a fault, so a part that is already done says so in its own.
fn finished_parts(s: &AppState, size: f32, p: &Palette) -> Vec<El> {
    let (Some(tp), Some(plate)) = (&s.layer_toolpath, &s.plate_layout) else {
        return Vec::new();
    };
    let map = PlateMap::of_bed(size, s.fab.plate_mm);
    let layer_h = s.slice_options.layer_height_mm.max(0.05);
    plate
        .placements
        .iter()
        .filter(|placed| is_finished(s, tp, placed))
        .filter_map(|placed| {
            let [x, y, w, h] = map.span(placed.bounds_xy);
            let layers = (s.part_height_mm(placed.part_id) / layer_h).ceil();
            let note = format!("Finished at layer {layers:.0}");
            let widest = (placed.part_name.chars().count() as f32 * MONO_SMALL.size * MONO_ADVANCE)
                .max(note.chars().count() as f32 * META.size * SANS_ADVANCE);
            (widest + 12.0 <= w && h >= 40.0).then(|| {
                col()
                    .key(format!("finished_{}", placed.part_id))
                    .absolute(x, y)
                    .size(w, h)
                    .center()
                    .gap(3.0)
                    .child(text(&placed.part_name).font(MONO_SMALL).color(p.text_muted))
                    .child(text(note).font(META).color(p.text_dim))
            })
        })
        .collect()
}

/// Where this layer puts plastic down, as `[min_x, min_y, max_x, max_y]` in plate millimetres.
fn printed_area<'a>(moves: impl Iterator<Item = &'a ToolpathMove>) -> Option<[f32; 4]> {
    let mut area: Option<[f32; 4]> = None;
    for m in moves.filter(|m| m.kind != ToolpathKind::Travel) {
        let r = m.width_mm * 0.5;
        for [x, y] in [m.from, m.to] {
            let [x0, y0, x1, y1] = area.unwrap_or([x, y, x, y]);
            area = Some([x0.min(x - r), y0.min(y - r), x1.max(x + r), y1.max(y + r)]);
        }
    }
    area
}

fn sample_arc_points(m: &ToolpathMove, map: PlateMap) -> Option<Vec<[f32; 2]>> {
    let ij = m.arc_ij?;
    let cx = m.from[0] + ij[0];
    let cy = m.from[1] + ij[1];
    let r = ij[0].hypot(ij[1]);
    if r < 1e-4 {
        return None;
    }
    let a_start = (m.from[1] - cy).atan2(m.from[0] - cx);
    let a_end = (m.to[1] - cy).atan2(m.to[0] - cx);
    let mut sweep = if m.clockwise {
        a_start - a_end
    } else {
        a_end - a_start
    };
    if sweep <= 1e-4 {
        sweep += std::f32::consts::TAU;
    }
    const SEGMENTS: usize = 24;
    let mut pts = Vec::with_capacity(SEGMENTS + 1);
    for k in 0..=SEGMENTS {
        let t = k as f32 / SEGMENTS as f32;
        let ang = if m.clockwise {
            a_start - sweep * t
        } else {
            a_start + sweep * t
        };
        pts.push(map.at([cx + r * ang.cos(), cy + r * ang.sin()]));
    }
    Some(pts)
}

/// Draws a layer's moves as beads of their real width, so neighbouring walls stay separate lines
/// as soon as there are pixels for it. `window` limits the work to what a detail shows.
fn draw_toolpath_moves(
    mut shape: Shape,
    tp: &LayerToolpath,
    map: PlateMap,
    show_travel: bool,
    window: Option<[f32; 4]>,
    p: &Palette,
) -> Shape {
    let inks = p.toolpath_inks();
    let visible = |m: &ToolpathMove| {
        let Some([x0, y0, x1, y1]) = window else {
            return true;
        };
        // An arc bows out past its end points, at most by its diameter.
        let bow = m.arc_ij.map_or(0.0, |[i, j]| i.hypot(j) * 2.0) + m.width_mm;
        m.from[0].max(m.to[0]) + bow >= x0
            && m.from[0].min(m.to[0]) - bow <= x1
            && m.from[1].max(m.to[1]) + bow >= y0
            && m.from[1].min(m.to[1]) - bow <= y1
    };
    let bead = |m: &ToolpathMove, min: f32| (m.width_mm * map.scale * 0.70).max(min);
    let style = StrokeStyle::new()
        .with_cap(LineCap::Round)
        .with_join(LineJoin::Round);

    // Back to front, so what matters most to a fit ends up on top.
    for (kind, min_width) in [
        (ToolpathKind::Travel, 0.75),
        (ToolpathKind::Support, 0.85),
        (ToolpathKind::Infill, 0.85),
        (ToolpathKind::InnerPerimeter, 0.85),
        (ToolpathKind::OuterPerimeter, 1.3),
        (ToolpathKind::AnalyticBoreArc, 1.7),
    ] {
        if kind == ToolpathKind::Travel && !show_travel {
            continue;
        }
        let ink = toolpath_ink(kind, &inks);
        // Moves that follow on from each other stroke as one line, with one join between them.
        let mut run: Vec<[f32; 2]> = Vec::new();
        let mut run_width = 0.0_f32;
        let mut tail = [f32::NAN; 2];
        let mut flush = |run: &mut Vec<[f32; 2]>, width: f32| {
            if run.len() > 1 {
                let points = std::mem::take(run);
                shape = std::mem::take(&mut shape).stroke_styled(
                    points,
                    false,
                    width,
                    style.clone(),
                    ink,
                );
            }
            run.clear();
        };
        for m in tp.moves.iter().filter(|m| m.kind == kind && visible(m)) {
            let width = if kind == ToolpathKind::Travel {
                min_width
            } else {
                bead(m, min_width)
            };
            let follows = (m.from[0] - tail[0]).hypot(m.from[1] - tail[1]) < 1e-3
                && (width - run_width).abs() < 0.05;
            if !follows {
                flush(&mut run, run_width);
                run.push(map.at(m.from));
                run_width = width;
            }
            match sample_arc_points(m, map) {
                Some(arc) => run.extend(arc.into_iter().skip(1)),
                None => run.push(map.at(m.to)),
            }
            tail = m.to;
        }
        flush(&mut run, run_width);
    }

    // What the stress field added goes over the walls and infill it strengthens.
    let mut r_run: Vec<[f32; 2]> = Vec::new();
    let mut r_width = 0.0_f32;
    let mut r_tail = [f32::NAN; 2];
    let mut flush_r = |run: &mut Vec<[f32; 2]>, width: f32| {
        if run.len() > 1 {
            let points = std::mem::take(run);
            shape = std::mem::take(&mut shape).stroke_styled(
                points,
                false,
                width,
                style.clone(),
                inks.reinforced,
            );
        }
        run.clear();
    };
    for m in tp.moves.iter().filter(|m| m.reinforced && visible(m)) {
        let width = bead(m, 1.55);
        let follows = (m.from[0] - r_tail[0]).hypot(m.from[1] - r_tail[1]) < 1e-3
            && (width - r_width).abs() < 0.05;
        if !follows {
            flush_r(&mut r_run, r_width);
            r_run.push(map.at(m.from));
            r_width = width;
        }
        match sample_arc_points(m, map) {
            Some(arc) => r_run.extend(arc.into_iter().skip(1)),
            None => r_run.push(map.at(m.to)),
        }
        r_tail = m.to;
    }
    flush_r(&mut r_run, r_width);

    let radius = (map.scale * 0.42).clamp(2.3, 4.6);
    for seam in &tp.seams {
        let ink = if seam.protected_avoided {
            p.pass
        } else {
            p.accent
        };
        shape = seam_dot(shape, map.at(seam.pos), radius, ink, p);
    }
    shape
}

fn toolpath_ink(kind: ToolpathKind, inks: &ToolpathInks) -> Color {
    match kind {
        ToolpathKind::OuterPerimeter => inks.outer,
        ToolpathKind::AnalyticBoreArc => inks.arc,
        ToolpathKind::InnerPerimeter => inks.inner,
        ToolpathKind::Infill => inks.infill,
        ToolpathKind::Support => inks.support,
        ToolpathKind::Travel => inks.travel,
    }
}

/// Where a contour starts and ends: an inked dot in a ring that lifts it off the wall beneath.
fn seam_dot(shape: Shape, [x, y]: [f32; 2], radius: f32, ink: Color, p: &Palette) -> Shape {
    let disc = |shape: Shape, r: f32, ink: Color| {
        shape.rounded_rect([x - r, y - r, r * 2.0, r * 2.0], r, ink)
    };
    // Large enough to sit across a wall, it also needs a gap around it to stay a separate mark.
    let shape = if radius > 4.0 {
        disc(shape, radius + 1.2, p.panel)
    } else {
        shape
    };
    disc(disc(shape, radius, p.text), radius * 0.56, ink)
}

fn dashed_rect(shape: Shape, [x, y, w, h]: [f32; 4], ink: Color) -> Shape {
    shape.stroke_styled(
        vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]],
        true,
        1.0,
        StrokeStyle::new()
            .with_dash_array([4.0, 3.0])
            .with_cap(LineCap::Butt),
        ink,
    )
}

/// The sliced section: a soft even-odd fill, so bores stay open, under crisp outlines.
fn contours(
    mut shape: Shape,
    segments: &[SliceSegment],
    map: PlateMap,
    width: f32,
    p: &Palette,
) -> Shape {
    let loops = chain_loops(segments);
    let mut area = Path::new();
    for (points, closed) in &loops {
        if *closed {
            let pts: Vec<[f32; 2]> = points.iter().map(|pt| map.at(*pt)).collect();
            area = area.polygon(pts);
        }
    }
    shape = shape.fill_path_with(&area, FillRule::EvenOdd, p.accent.alpha(0.16));
    for (points, closed) in loops {
        let pts: Vec<[f32; 2]> = points.into_iter().map(|pt| map.at(pt)).collect();
        shape = shape.stroke_styled(
            pts,
            closed,
            width,
            StrokeStyle::new()
                .with_cap(LineCap::Round)
                .with_join(LineJoin::Round),
            p.accent_ink,
        );
    }
    shape
}

/// Joins loose slice segments end to end. Returns each polyline and whether it closed.
pub(super) fn chain_loops(segments: &[SliceSegment]) -> Vec<(Vec<[f32; 2]>, bool)> {
    let key = |pt: [f32; 2]| {
        (
            (pt[0] * 200.0).round() as i32,
            (pt[1] * 200.0).round() as i32,
        )
    };
    let mut at: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    for (idx, seg) in segments.iter().enumerate() {
        at.entry(key(seg.a)).or_default().push(idx);
        at.entry(key(seg.b)).or_default().push(idx);
    }
    let mut used = vec![false; segments.len()];
    let mut out = Vec::new();
    for first in 0..segments.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        let start = key(segments[first].a);
        let mut points = vec![segments[first].a, segments[first].b];
        let mut tail = segments[first].b;
        let mut closed = false;
        loop {
            if key(tail) == start {
                closed = points.len() > 3;
                break;
            }
            let next = at
                .get(&key(tail))
                .and_then(|ids| ids.iter().copied().find(|id| !used[*id]));
            let Some(next) = next else { break };
            used[next] = true;
            let seg = &segments[next];
            tail = if key(seg.a) == key(tail) {
                seg.b
            } else {
                seg.a
            };
            points.push(tail);
        }
        if closed {
            points.pop();
        }
        out.push((straighten(points, closed), closed));
    }
    out
}

/// Drops points that sit on a straight run, so an outline strokes as one clean edge instead of a
/// joint at every triangle the slicer crossed.
fn straighten(points: Vec<[f32; 2]>, closed: bool) -> Vec<[f32; 2]> {
    const TOLERANCE_MM: f32 = 0.01;
    let n = points.len();
    if n < 3 {
        return points;
    }
    let mut out: Vec<[f32; 2]> = Vec::with_capacity(n);
    for (i, pt) in points.iter().copied().enumerate() {
        if !closed && (i == 0 || i == n - 1) {
            out.push(pt);
            continue;
        }
        let prev = out.last().copied().unwrap_or(points[(i + n - 1) % n]);
        let next = points[(i + 1) % n];
        let (ax, ay) = (next[0] - prev[0], next[1] - prev[1]);
        let (bx, by) = (pt[0] - prev[0], pt[1] - prev[1]);
        let run = ax.hypot(ay);
        let off_line = if run > 1e-6 {
            (ax * by - ay * bx).abs() / run
        } else {
            f32::MAX
        };
        if off_line > TOLERANCE_MM {
            out.push(pt);
        }
    }
    if out.len() < 3 && closed { points } else { out }
}

/// Narrowest lens that still carries its caption.
const LENS_MIN_W: f32 = 232.0;

/// What the detail lens looks at, in plate millimetres.
pub(super) struct Detail {
    pub(super) window: [f32; 4],
    pub(super) scale: f32,
    /// What the caption measures: the whole print on this layer, or the part of it in view.
    size: [f32; 2],
    /// The bore in view, when the lens closes in on one instead of showing the whole layer.
    pub(super) face: Option<String>,
}

impl Detail {
    /// Chooses the view for a lens of at most `room` points. The whole layer, if that comes out
    /// large enough to tell walls apart; otherwise the corner of a part and the bore inside it,
    /// where arcs, walls, fill and seams all meet.
    pub(super) fn choose(
        tp: &LayerToolpath,
        placed: &[PlatePlacement],
        plate_scale: f32,
        room: [f32; 2],
    ) -> Option<Self> {
        const MARGIN: f32 = 1.0;
        const WHOLE: f32 = 2.4;
        const CLOSEST: f32 = 6.0;
        let grow = |[x0, y0, x1, y1]: [f32; 4], by: f32| [x0 - by, y0 - by, x1 + by, y1 + by];
        let fit = |[x0, y0, x1, y1]: [f32; 4]| (room[0] / (x1 - x0)).min(room[1] / (y1 - y0));

        let printed = printed_area(tp.moves.iter())?;
        let all = grow(printed, MARGIN);
        let scale = fit(all).min(plate_scale * CLOSEST);
        if scale >= plate_scale * WHOLE {
            return Some(Self {
                window: all,
                scale,
                size: [printed[2] - printed[0], printed[3] - printed[1]],
                face: None,
            });
        }

        // A part with bores on this layer before one without, then from the left.
        let inside = |[x0, y0, x1, y1]: [f32; 4], m: &ToolpathMove| {
            (x0..=x1).contains(&m.from[0]) && (y0..=y1).contains(&m.from[1])
        };
        let bore_in = |part: [f32; 4]| {
            tp.moves
                .iter()
                .filter(|m| m.kind == ToolpathKind::AnalyticBoreArc && inside(part, m))
                .filter_map(|m| {
                    let [i, j] = m.arc_ij?;
                    let (center, r) = ([m.from[0] + i, m.from[1] + j], i.hypot(j));
                    let away = (center[0] - part[0]).hypot(center[1] - part[3]);
                    Some((away, center, r, m.face_path.clone()))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
        };
        let (part, bore) = placed
            .iter()
            .filter_map(|p| printed_area(tp.moves.iter().filter(|m| inside(p.bounds_xy, m))))
            .map(|part| (part, bore_in(part)))
            .min_by(|(a, a_bore), (b, b_bore)| {
                (a_bore.is_none().cmp(&b_bore.is_none())).then(a[0].total_cmp(&b[0]))
            })?;
        let corner = [part[0], part[3]];

        let limits = (plate_scale * 3.0, plate_scale * CLOSEST);
        // The boss around a bore is a few walls thick, and belongs in the picture with it.
        const BOSS: f32 = 1.4;
        let (mut focus, face) = match bore {
            Some((_, [cx, cy], r, face)) => {
                let reach = r + BOSS;
                let bore = [cx - reach, cy - reach, cx + reach, cy + reach];
                let with_corner = [
                    corner[0].min(bore[0]),
                    bore[1],
                    bore[2],
                    corner[1].max(bore[3]),
                ];
                let focus = if fit(grow(with_corner, MARGIN)) >= limits.0 {
                    with_corner
                } else {
                    bore
                };
                (focus, face)
            }
            None => {
                let reach = room[1] / (plate_scale * 4.5) - MARGIN * 2.0;
                (
                    [corner[0], corner[1] - reach, corner[0] + reach, corner[1]],
                    None,
                )
            }
        };
        focus = grow(focus, MARGIN);
        let scale = fit(focus).clamp(limits.0, limits.1);
        // Fill the lens from the focus towards the middle of the part.
        let lens_w = (room[1] * 2.2).max(LENS_MIN_W).min(room[0]);
        let (w, h) = (lens_w / scale, room[1] / scale);
        Some(Self {
            window: [focus[0], focus[3] - h, focus[0] + w, focus[3]],
            scale,
            size: [w, h],
            face,
        })
    }
}

/// A magnified detail in the empty upper plate. Small parts sit in a few square centimetres of a
/// 256 mm plate, so the plate alone can't show whether a toolpath is right.
fn loupe(s: &AppState, size: f32, p: &Palette) -> Vec<El> {
    const INSET: f32 = 16.0;
    const CAPTION: f32 = 26.0;
    let (Some(tp), Some(plate)) = (&s.layer_toolpath, &s.plate_layout) else {
        return Vec::new();
    };
    if !plate.fits || plate.placements.is_empty() {
        return Vec::new();
    }
    let bed = PlateMap::of_bed(size, s.fab.plate_mm);
    // Between the strip kept clear along the back edge and the first part.
    let back = plate
        .exclusion_zones
        .iter()
        .filter(|zone| zone.max_xy[0] - zone.min_xy[0] > plate.plate_mm[0] * 0.5)
        .map(|zone| bed.at(zone.min_xy)[1])
        .filter(|&y| y < size * 0.5)
        .fold(0.0, f32::max);
    let parts_top = plate
        .placements
        .iter()
        .map(|placed| bed.span(placed.bounds_xy)[1])
        .fold(size, f32::min);
    let top = (back + 11.0).round();
    let room = [
        size - INSET * 2.0,
        (parts_top - 4.0 - 18.0 - top - CAPTION).min(size * 0.36),
    ];
    if room[1] < 52.0 {
        return Vec::new();
    }
    let Some(detail) = Detail::choose(tp, &plate.placements, bed.scale, room) else {
        return Vec::new();
    };

    let [x0, y0, x1, y1] = detail.window;
    let (w, h) = (
        ((x1 - x0) * detail.scale)
            .max(LENS_MIN_W.min(room[0]))
            .round(),
        ((y1 - y0) * detail.scale).round(),
    );
    let left = ((size - w) * 0.5).round();
    let map = PlateMap {
        center: [(x0 + x1) * 0.5, (y0 + y1) * 0.5],
        origin: [w * 0.5, h * 0.5],
        scale: detail.scale,
    };
    // The lens may be wider than what it was asked to show; draw whatever it covers.
    let half = [w * 0.5 / detail.scale, h * 0.5 / detail.scale];
    let covered = [
        map.center[0] - half[0],
        map.center[1] - half[1],
        map.center[0] + half[0],
        map.center[1] + half[1],
    ];

    let bottom = top + h + CAPTION;
    // The leaders end on a frame around what the lens shows, or on a part's own outline when that
    // is the same thing: two lines a hair apart would only look like a mistake.
    let outlined = plate.placements.iter().find(|placed| {
        let sides = placed.bounds_xy.iter().zip(&detail.window);
        sides.into_iter().all(|(a, b)| (a - b).abs() < 1.6)
    });
    let mut leaders = Shape::new();
    let [fx, fy, fw, _] = match outlined {
        Some(placed) => {
            let [x, y, w, h] = bed.span(placed.bounds_xy);
            [x - 4.0, y - 4.0, w + 8.0, h + 8.0]
        }
        None => {
            let [x, y, w, h] = bed.span(detail.window);
            leaders = leaders
                .rect([x, y, w, h], p.text.alpha(0.05))
                .stroke_styled(
                    vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]],
                    true,
                    1.0,
                    StrokeStyle::new().with_join(LineJoin::Miter),
                    p.text.alpha(0.55),
                );
            [x, y, w, h]
        }
    };
    for (from, to) in [(left + 7.0, fx), (left + w - 7.0, fx + fw)] {
        leaders = leaders.line(
            [from, bottom],
            [to, fy],
            1.0,
            LineCap::Butt,
            p.text.alpha(0.24),
        );
    }

    // Up close, only what this layer prints.
    let ears = if tp.layer_index == 0 {
        draw_mouse_ears(Shape::new(), s, tp, map, p)
    } else {
        Shape::new()
    };
    let drawing = draw_toolpath_moves(ears, tp, map, s.gcode_show_travel, Some(covered), p);
    let size_mm = format!("{:.1} × {:.1} mm", detail.size[0], detail.size[1]);
    // A narrow lens names the bore rather than its own size.
    let named = detail
        .face
        .as_ref()
        .map_or(0, |face| face.chars().count() + 2);
    let caption_w = (named + size_mm.chars().count()) as f32 * MONO_SMALL.size * MONO_ADVANCE;
    let show_size = named == 0 || caption_w + 110.0 <= w;
    let mut title = row().gap(8.0).items_baseline().child(
        text(format!("Detail {:.1}×", detail.scale / bed.scale))
            .font(META)
            .color(p.text_dim),
    );
    if let Some(face) = &detail.face {
        title = title.child(face_path(face, p));
    }
    let radius = p.rounded(1.2);
    vec![
        canvas(leaders).absolute(0.0, 0.0).size(size, size),
        col()
            .key("layer_loupe")
            .absolute(left, top)
            .size(w, h + CAPTION)
            .radius(radius)
            .fill(p.panel)
            .border(1.0, p.border_strong)
            .shadow(6.0, 20.0, p.shadow)
            .child(
                el().size(w, h)
                    .clip_rounded(radius)
                    .child(canvas(drawing).absolute(0.0, 0.0).size(w, h)),
            )
            .child(
                row()
                    .w_full()
                    .h(CAPTION)
                    .px(12.0)
                    .items_center()
                    .justify_between()
                    .border_sides([1.0, 0.0, 0.0, 0.0], p.border)
                    .child(title)
                    .children(
                        show_size.then(|| text(size_mm).font(MONO_SMALL).color(p.text_muted)),
                    ),
            ),
    ]
}
