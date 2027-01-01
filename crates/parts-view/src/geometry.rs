#![forbid(unsafe_code)]

//! CPU-side geometry packing for the 3D CAD viewport: solid mesh attributes,
//! build-plate ground grid, feature edges, and NDC screen-corner XYZ triad.

use std::collections::HashMap;
use std::hash::{Hash, Hasher};

use parts_geom::{Aabb, EdgeSegment, PartKind, SceneMesh, Vec3};

use crate::caliper::CaliperOverlayLine;
use crate::{CamPreviewOverlay, OrbitCamera, SectionAxis};

/// Number of `f32` scalars per packed solid vertex (`pos3 + normal3 + color3 + meta4`).
pub const SOLID_VERTEX_FLOATS: usize = 13;
/// Byte stride of one packed solid vertex (`52` bytes).
pub const SOLID_VERTEX_STRIDE: u64 = (SOLID_VERTEX_FLOATS * 4) as u64;

/// Number of `f32` scalars per packed 3D line vertex (`pos3 + color4 + meta2`).
pub const LINE_VERTEX_FLOATS: usize = 9;
/// Byte stride of one packed 3D line vertex (`36` bytes).
pub const LINE_VERTEX_STRIDE: u64 = (LINE_VERTEX_FLOATS * 4) as u64;

/// Number of `f32` scalars per packed NDC triad vertex (`ndc2 + color4`).
pub const TRIAD_VERTEX_FLOATS: usize = 6;
/// Byte stride of one packed NDC triad vertex (`24` bytes).
pub const TRIAD_VERTEX_STRIDE: u64 = (TRIAD_VERTEX_FLOATS * 4) as u64;

/// Number of `f32` scalars per packed 3D caliper overlay vertex (`pos3 + other3 + color4 + width_side2`).
pub const CALIPER_VERTEX_FLOATS: usize = 12;
/// Byte stride of one packed 3D caliper overlay vertex (`48` bytes).
pub const CALIPER_VERTEX_STRIDE: u64 = (CALIPER_VERTEX_FLOATS * 4) as u64;

/// Signature identifying uploaded mesh buffers so camera orbit/pan/zoom/selection
/// never trigger redundant GPU vertex/index/edge re-uploads.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MeshUploadKey {
    pub mesh_rev: u64,
    pub explode_bits: u32,
    pub hidden_hash: u64,
    pub edge_color_bits: [u32; 4],
    pub stress_rev: u64,
    pub scalar_mode: bool,
    pub default_scalar_bits: u32,
    pub cam_stock_active: bool,
    pub cam_preview_rev: u64,
}

impl MeshUploadKey {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        mesh_rev: u64,
        explode: f32,
        hidden_parts: &[bool],
        edge_color: [f32; 4],
        stress_rev: u64,
        scalar_mode: bool,
        default_scalar: f32,
        cam_stock_active: bool,
        cam_preview_rev: u64,
    ) -> Self {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        hidden_parts.hash(&mut h);
        Self {
            mesh_rev,
            explode_bits: explode.to_bits(),
            hidden_hash: h.finish(),
            edge_color_bits: edge_color.map(f32::to_bits),
            stress_rev,
            scalar_mode,
            default_scalar_bits: default_scalar.to_bits(),
            cam_stock_active,
            cam_preview_rev,
        }
    }
}

/// Signature identifying uploaded build-plate ground grid geometry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GridUploadKey {
    pub extent_bits: u32,
    pub grid_color_bits: [u32; 4],
    pub is_light: bool,
}

impl GridUploadKey {
    pub fn new(extent: f32, grid_color: [f32; 4], is_light: bool) -> Self {
        Self {
            extent_bits: extent.to_bits(),
            grid_color_bits: grid_color.map(f32::to_bits),
            is_light,
        }
    }
}

/// Computes effective mesh bounds, falling back to vertex extents if `mesh.bounds` is unset.
pub fn effective_bounds(mesh: &SceneMesh) -> Aabb {
    if mesh.bounds.is_valid() {
        return mesh.bounds;
    }
    let mut b = Aabb::EMPTY;
    for v in &mesh.vertices {
        b.include_point(Vec3::from_array(v.pos));
    }
    b
}

/// Computes the world-space section clip plane `(nx, ny, nz, d)` from mesh bounds and axis/fraction.
pub fn compute_section_plane(bounds: &Aabb, axis: SectionAxis, frac: f32) -> Option<[f32; 4]> {
    if !bounds.is_valid() {
        return None;
    }
    let t = frac.clamp(0.05, 0.95);
    match axis {
        SectionAxis::None => None,
        SectionAxis::X => {
            let cut = bounds.min.x + (bounds.max.x - bounds.min.x) * t;
            Some([1.0, 0.0, 0.0, -cut])
        }
        SectionAxis::Y => {
            let cut = bounds.min.y + (bounds.max.y - bounds.min.y) * t;
            Some([0.0, -1.0, 0.0, cut])
        }
        SectionAxis::Z => {
            let cut = bounds.min.z + (bounds.max.z - bounds.min.z) * t;
            Some([0.0, 0.0, 1.0, -cut])
        }
    }
}

/// Determines whether a background color represents a light studio theme.
#[inline]
pub fn is_light_bg(bg_color: [f32; 4]) -> bool {
    let luma = 0.2126 * bg_color[0] + 0.7152 * bg_color[1] + 0.0722 * bg_color[2];
    luma > 0.5
}

/// Computes the half-extent of the Z=0 build plate grid (at least 120 mm, expanding cleanly
/// in 50 mm steps for larger assemblies).
pub fn grid_extent_for_bounds(bounds: &Aabb) -> f32 {
    if !bounds.is_valid() {
        return 120.0;
    }
    let max_xy = bounds
        .min
        .x
        .abs()
        .max(bounds.max.x.abs())
        .max(bounds.min.y.abs())
        .max(bounds.max.y.abs());
    if max_xy <= 110.0 {
        120.0
    } else {
        ((max_xy * 1.25 / 50.0).ceil() * 50.0).clamp(120.0, 300.0)
    }
}

/// Packs exploded visible solid mesh geometry into `[f32; 13]` solid vertices and `u32` indices.
/// When `scalar_field` is `Some((vals, default_val))`, writes the normalized per-vertex scalar
/// field value (clamped to [0, 1], with values below -0.5 preserved as the -1 sentinel) into
/// the `overhang_deg` float slot (slot 10) using the original `SceneMesh.vertices` index prior to
/// visibility remapping.
pub fn pack_solid_vertices(
    mesh: &SceneMesh,
    explode: f32,
    hidden_parts: &[bool],
    scalar_field: Option<(&[f32], f32)>,
) -> (Vec<f32>, Vec<u32>) {
    let part_bought: HashMap<u32, bool> = mesh
        .parts
        .iter()
        .map(|p| (p.part_id, matches!(p.kind, PartKind::Bought { .. })))
        .collect();
    let face_bought: HashMap<u32, bool> = mesh
        .faces
        .iter()
        .map(|f| (f.face_id, f.is_bought))
        .collect();

    let mut solid_floats = Vec::with_capacity(mesh.vertices.len() * SOLID_VERTEX_FLOATS);
    let mut indices = Vec::with_capacity(mesh.indices.len());
    let mut remap = vec![u32::MAX; mesh.vertices.len()];
    let mut next_vert = 0u32;

    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if mesh.is_part_hidden(v0.part_id, hidden_parts) {
            continue;
        }
        let off = mesh.part_explode_offset(v0.part_id, explode);
        for &idx in tri {
            let orig_vert_idx = idx as usize;
            let mapped = if remap[orig_vert_idx] != u32::MAX {
                remap[orig_vert_idx]
            } else {
                let v = mesh.vertices[orig_vert_idx];
                let is_bought = face_bought
                    .get(&v.face_id)
                    .copied()
                    .or_else(|| part_bought.get(&v.part_id).copied())
                    .unwrap_or(false);
                let slot10 = match scalar_field {
                    Some((vals, default_val)) => {
                        let raw = vals
                            .get(orig_vert_idx)
                            .copied()
                            .filter(|v| v.is_finite())
                            .unwrap_or(default_val);
                        if raw < -0.5 {
                            -1.0
                        } else {
                            raw.clamp(0.0, 1.0)
                        }
                    }
                    None => v.overhang_deg,
                };
                solid_floats.extend_from_slice(&[
                    v.pos[0] + off.x,
                    v.pos[1] + off.y,
                    v.pos[2] + off.z,
                    v.normal[0],
                    v.normal[1],
                    v.normal[2],
                    v.color[0],
                    v.color[1],
                    v.color[2],
                    v.face_id as f32,
                    slot10,
                    v.diff_tag,
                    if is_bought { 1.0 } else { 0.0 },
                ]);
                let new_i = next_vert;
                next_vert += 1;
                remap[orig_vert_idx] = new_i;
                new_i
            };
            indices.push(mapped);
        }
    }

    (solid_floats, indices)
}

/// Packs exploded visible mesh geometry into `[f32; 13]` solid vertices, `u32` indices,
/// and `[f32; 9]` CAD feature edge vertices.
pub fn pack_scene_geometry(
    mesh: &SceneMesh,
    explode: f32,
    hidden_parts: &[bool],
    edge_color: [f32; 4],
    scalar_field: Option<(&[f32], f32)>,
) -> (Vec<f32>, Vec<u32>, Vec<f32>) {
    let (solid_floats, indices) = pack_solid_vertices(mesh, explode, hidden_parts, scalar_field);

    let mut edges = Vec::with_capacity(mesh.edges.len());
    for e in &mesh.edges {
        if mesh.is_part_hidden(e.part_id, hidden_parts) {
            continue;
        }
        let off = mesh.part_explode_offset(e.part_id, explode);
        edges.push(EdgeSegment {
            a: [e.a[0] + off.x, e.a[1] + off.y, e.a[2] + off.z],
            b: [e.b[0] + off.x, e.b[1] + off.y, e.b[2] + off.z],
            part_id: e.part_id,
            face_id: e.face_id,
        });
    }

    let edge_floats = pack_feature_edges(&edges, edge_color);
    (solid_floats, indices, edge_floats)
}

/// Packs sharp CAD feature edges into `[f32; 9]` line vertices (`meta.x = 2.0` -> CAD edge).
pub fn pack_feature_edges(edges: &[EdgeSegment], edge_color: [f32; 4]) -> Vec<f32> {
    let mut out = Vec::with_capacity(edges.len() * 2 * LINE_VERTEX_FLOATS);
    let [r, g, b, a] = edge_color;
    for e in edges {
        let fid = e.face_id as f32;
        out.extend_from_slice(&[e.a[0], e.a[1], e.a[2], r, g, b, a, 2.0, fid]);
        out.extend_from_slice(&[e.b[0], e.b[1], e.b[2], r, g, b, a, 2.0, fid]);
    }
    out
}

/// Builds the Z = 0 build-plate ground grid: 10 mm minor lines, 50 mm major lines,
/// plus subtle X (red) and Y (green) center axes.
pub fn build_ground_grid(extent: f32, grid_color: [f32; 4], is_light: bool) -> Vec<f32> {
    let steps = (extent / 10.0).round().max(1.0) as i32;
    let span = steps as f32 * 10.0;

    let minor_col = [
        grid_color[0],
        grid_color[1],
        grid_color[2],
        (grid_color[3] * 0.42).clamp(0.08, 0.50),
    ];
    let major_col = if is_light {
        [
            (grid_color[0] * 0.78).clamp(0.0, 1.0),
            (grid_color[1] * 0.78).clamp(0.0, 1.0),
            (grid_color[2] * 0.78).clamp(0.0, 1.0),
            (grid_color[3] * 0.88).clamp(0.20, 0.85),
        ]
    } else {
        [
            (grid_color[0] * 1.32 + 0.05).clamp(0.0, 1.0),
            (grid_color[1] * 1.32 + 0.05).clamp(0.0, 1.0),
            (grid_color[2] * 1.32 + 0.05).clamp(0.0, 1.0),
            (grid_color[3] * 0.88).clamp(0.22, 0.85),
        ]
    };

    let mut out = Vec::with_capacity(((steps as usize * 4) + 12) * 2 * LINE_VERTEX_FLOATS);
    let push_seg = |buf: &mut Vec<f32>, a: [f32; 3], b: [f32; 3], c: [f32; 4], kind: f32| {
        buf.extend_from_slice(&[a[0], a[1], a[2], c[0], c[1], c[2], c[3], kind, 0.0]);
        buf.extend_from_slice(&[b[0], b[1], b[2], c[0], c[1], c[2], c[3], kind, 0.0]);
    };

    for i in -steps..=steps {
        if i == 0 {
            continue;
        }
        let coord = i as f32 * 10.0;
        let col = if i % 5 == 0 { major_col } else { minor_col };
        // Line parallel to Y axis (at X = coord)
        push_seg(&mut out, [coord, -span, 0.0], [coord, span, 0.0], col, 0.0);
        // Line parallel to X axis (at Y = coord)
        push_seg(&mut out, [-span, coord, 0.0], [span, coord, 0.0], col, 0.0);
    }

    // Center build-plate axes (slightly elevated via kind = 1.0 depth nudge).
    let (x_pos, x_neg, y_pos, y_neg) = if is_light {
        (
            [0.82, 0.22, 0.22, 0.78],
            [0.72, 0.30, 0.30, 0.34],
            [0.16, 0.64, 0.36, 0.78],
            [0.24, 0.56, 0.36, 0.34],
        )
    } else {
        (
            [0.92, 0.30, 0.30, 0.80],
            [0.74, 0.28, 0.28, 0.34],
            [0.22, 0.80, 0.46, 0.80],
            [0.22, 0.62, 0.38, 0.34],
        )
    };
    push_seg(&mut out, [0.0, 0.0, 0.0], [span, 0.0, 0.0], x_pos, 1.0);
    push_seg(&mut out, [-span, 0.0, 0.0], [0.0, 0.0, 0.0], x_neg, 1.0);
    push_seg(&mut out, [0.0, 0.0, 0.0], [0.0, span, 0.0], y_pos, 1.0);
    push_seg(&mut out, [0.0, -span, 0.0], [0.0, 0.0, 0.0], y_neg, 1.0);

    out
}

/// Builds a compact, depth-sorted screen-corner XYZ orientation triad in NDC (`TriangleList`).
/// Uses crisp anti-aliased geometry: subtle circular dial disc, thick depth-sorted X/Y/Z shafts,
/// colored circular endpoint badges, and crisp geometric X/Y/Z vector glyphs.
pub fn build_triad_geometry(
    camera: &OrbitCamera,
    viewport_w: f32,
    viewport_h: f32,
    is_light: bool,
) -> Vec<f32> {
    let w = viewport_w.max(1.0);
    let h = viewport_h.max(1.0);
    let px_x = 2.0 / w;
    let px_y = 2.0 / h;

    // Proportional gizmo radius in render-target pixels so it stays crisp at 1x, 2x, and quad views.
    let radius = (w.min(h) * 0.056).clamp(18.0, 48.0);
    let pad = radius * 0.78;
    let cx = -1.0 + (radius + pad) * px_x;
    let cy = -1.0 + (radius + pad) * px_y;

    let mut out = Vec::with_capacity(420 * TRIAD_VERTEX_FLOATS);

    let to_ndc = |dx_px: f32, dy_px: f32| -> [f32; 2] { [cx + dx_px * px_x, cy + dy_px * px_y] };

    let push_tri = |buf: &mut Vec<f32>, p0: [f32; 2], p1: [f32; 2], p2: [f32; 2], c: [f32; 4]| {
        buf.extend_from_slice(&[p0[0], p0[1], c[0], c[1], c[2], c[3]]);
        buf.extend_from_slice(&[p1[0], p1[1], c[0], c[1], c[2], c[3]]);
        buf.extend_from_slice(&[p2[0], p2[1], c[0], c[1], c[2], c[3]]);
    };

    let push_disc = |buf: &mut Vec<f32>, ox: f32, oy: f32, r_px: f32, segs: usize, c: [f32; 4]| {
        let center = to_ndc(ox, oy);
        let step = std::f32::consts::TAU / segs as f32;
        for i in 0..segs {
            let a0 = i as f32 * step;
            let a1 = (i + 1) as f32 * step;
            let p0 = to_ndc(ox + r_px * a0.cos(), oy + r_px * a0.sin());
            let p1 = to_ndc(ox + r_px * a1.cos(), oy + r_px * a1.sin());
            push_tri(buf, center, p0, p1, c);
        }
    };

    let push_ring =
        |buf: &mut Vec<f32>, ox: f32, oy: f32, r_in: f32, r_out: f32, segs: usize, c: [f32; 4]| {
            let step = std::f32::consts::TAU / segs as f32;
            for i in 0..segs {
                let a0 = i as f32 * step;
                let a1 = (i + 1) as f32 * step;
                let (c0, s0) = (a0.cos(), a0.sin());
                let (c1, s1) = (a1.cos(), a1.sin());
                let i0 = to_ndc(ox + r_in * c0, oy + r_in * s0);
                let o0 = to_ndc(ox + r_out * c0, oy + r_out * s0);
                let i1 = to_ndc(ox + r_in * c1, oy + r_in * s1);
                let o1 = to_ndc(ox + r_out * c1, oy + r_out * s1);
                push_tri(buf, i0, o0, o1, c);
                push_tri(buf, i0, o1, i1, c);
            }
        };

    let push_stick =
        |buf: &mut Vec<f32>, a_px: [f32; 2], b_px: [f32; 2], half_w: f32, c: [f32; 4]| {
            let dx = b_px[0] - a_px[0];
            let dy = b_px[1] - a_px[1];
            let len = (dx * dx + dy * dy).sqrt();
            if len < 0.25 {
                return;
            }
            let nx = -dy / len * half_w;
            let ny = dx / len * half_w;
            let v0 = to_ndc(a_px[0] - nx, a_px[1] - ny);
            let v1 = to_ndc(a_px[0] + nx, a_px[1] + ny);
            let v2 = to_ndc(b_px[0] + nx, b_px[1] + ny);
            let v3 = to_ndc(b_px[0] - nx, b_px[1] - ny);
            push_tri(buf, v0, v1, v2, c);
            push_tri(buf, v0, v2, v3, c);
        };

    // Subtle circular studio dial backing.
    let (disc_col, ring_col, pivot_col) = if is_light {
        (
            [0.93, 0.94, 0.96, 0.62],
            [0.62, 0.66, 0.72, 0.42],
            [0.35, 0.38, 0.44, 0.90],
        )
    } else {
        (
            [0.06, 0.07, 0.09, 0.56],
            [0.32, 0.36, 0.44, 0.38],
            [0.72, 0.76, 0.82, 0.92],
        )
    };
    let dial_r = radius * 1.24;
    push_disc(&mut out, 0.0, 0.0, dial_r, 24, disc_col);
    push_ring(
        &mut out,
        0.0,
        0.0,
        dial_r - (radius * 0.045).max(1.0),
        dial_r,
        24,
        ring_col,
    );

    // Camera basis matching Mat4::look_at(eye, target, Vec3::Z).
    let eye = camera.eye();
    let fwd = camera.target.sub(eye).normalize();
    let right = fwd.cross(Vec3::Z).normalize();
    let cam_up = right.cross(fwd).normalize();

    struct AxisDraw {
        label: u8,
        sx: f32,
        sy: f32,
        depth: f32, // larger dot(fwd) is farther from camera
        color: [f32; 4],
        neg_color: [f32; 4],
    }

    let raw_axes = [
        (
            b'X',
            Vec3::X,
            [0.937, 0.267, 0.267, 1.0],
            [0.68, 0.24, 0.24, 0.45],
        ),
        (
            b'Y',
            Vec3::Y,
            [0.133, 0.773, 0.369, 1.0],
            [0.20, 0.56, 0.34, 0.45],
        ),
        (
            b'Z',
            Vec3::Z,
            [0.231, 0.510, 0.965, 1.0],
            [0.24, 0.40, 0.68, 0.45],
        ),
    ];

    let mut axes: Vec<AxisDraw> = raw_axes
        .into_iter()
        .map(|(label, vec, color, neg_color)| AxisDraw {
            label,
            sx: vec.dot(right),
            sy: vec.dot(cam_up),
            depth: vec.dot(fwd),
            color,
            neg_color,
        })
        .collect();

    // Sort back-to-front (largest forward depth first).
    axes.sort_by(|a, b| b.depth.total_cmp(&a.depth));

    let shaft_half = (radius * 0.055).max(1.1);
    let badge_r = (radius * 0.24).max(4.5);
    let glyph_half = (badge_r * 0.17).max(0.85);
    let glyph_s = badge_r * 0.48;

    // Draw subtle negative stubs first.
    for ax in &axes {
        let neg_end = [-ax.sx * radius * 0.36, -ax.sy * radius * 0.36];
        push_stick(
            &mut out,
            [0.0, 0.0],
            neg_end,
            shaft_half * 0.7,
            ax.neg_color,
        );
    }

    // Center origin pivot dot.
    push_disc(&mut out, 0.0, 0.0, (radius * 0.095).max(2.0), 10, pivot_col);

    // Draw positive shafts + endpoint circles + crisp X/Y/Z glyphs back-to-front.
    let glyph_col = [0.98, 0.99, 1.0, 0.98];
    for ax in &axes {
        // Slightly dim axes pointing away from camera for instant 3D depth cue.
        let fade = if ax.depth > 0.15 { 0.76 } else { 1.0 };
        let col = [
            ax.color[0] * fade,
            ax.color[1] * fade,
            ax.color[2] * fade,
            1.0,
        ];
        let tip = [ax.sx * radius * 0.90, ax.sy * radius * 0.90];
        let shaft_end = [ax.sx * radius * 0.76, ax.sy * radius * 0.76];
        push_stick(&mut out, [0.0, 0.0], shaft_end, shaft_half, col);
        push_disc(&mut out, tip[0], tip[1], badge_r, 14, col);

        // Tiny crisp vector letter inside endpoint badge.
        let (gx, gy) = (tip[0], tip[1]);
        match ax.label {
            b'X' => {
                push_stick(
                    &mut out,
                    [gx - glyph_s, gy - glyph_s],
                    [gx + glyph_s, gy + glyph_s],
                    glyph_half,
                    glyph_col,
                );
                push_stick(
                    &mut out,
                    [gx - glyph_s, gy + glyph_s],
                    [gx + glyph_s, gy - glyph_s],
                    glyph_half,
                    glyph_col,
                );
            }
            b'Y' => {
                push_stick(
                    &mut out,
                    [gx - glyph_s, gy + glyph_s],
                    [gx, gy],
                    glyph_half,
                    glyph_col,
                );
                push_stick(
                    &mut out,
                    [gx + glyph_s, gy + glyph_s],
                    [gx, gy],
                    glyph_half,
                    glyph_col,
                );
                push_stick(
                    &mut out,
                    [gx, gy],
                    [gx, gy - glyph_s * 1.05],
                    glyph_half,
                    glyph_col,
                );
            }
            _ => {
                // 'Z'
                push_stick(
                    &mut out,
                    [gx - glyph_s, gy + glyph_s],
                    [gx + glyph_s, gy + glyph_s],
                    glyph_half,
                    glyph_col,
                );
                push_stick(
                    &mut out,
                    [gx + glyph_s, gy + glyph_s],
                    [gx - glyph_s, gy - glyph_s],
                    glyph_half,
                    glyph_col,
                );
                push_stick(
                    &mut out,
                    [gx - glyph_s, gy - glyph_s],
                    [gx + glyph_s, gy - glyph_s],
                    glyph_half,
                    glyph_col,
                );
            }
        }
    }

    out
}

/// Builds screen-space-extruded 3D caliper overlay geometry (`TriangleList`):
/// dark contrast halo casing first, followed by vivid signal-amber/gold dimension line,
/// perpendicular `tick_length_mm` (default 3 mm) end-tick crossbars, and 3D octahedral diamond
/// endpoint markers at `point_a` and `point_b`.
pub fn build_caliper_overlay_geometry(overlay: &CaliperOverlayLine) -> Vec<f32> {
    let a = overlay.point_a;
    let b = overlay.point_b;
    let delta = b.sub(a);
    let dist = delta.len();
    let dir = if dist > 1e-4 {
        delta.scale(1.0 / dist)
    } else {
        Vec3::X
    };
    let ref_v = if dir.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
    let u = dir.cross(ref_v).normalize();
    let v = dir.cross(u).normalize();

    let tick_half = (overlay.tick_length_mm * 0.5).max(0.5);
    let diamond_r = (overlay.tick_length_mm * 0.45).clamp(0.75, 2.2);
    let diamond_col = [
        overlay.color[0],
        (overlay.color[1] + 0.10).min(1.0),
        (overlay.color[2] + 0.08).min(1.0),
        overlay.color[3],
    ];

    struct Seg {
        p0: Vec3,
        p1: Vec3,
        core_half_w: f32,
        halo_half_w: f32,
        color: [f32; 4],
    }

    let mut segs: Vec<Seg> = Vec::with_capacity(32);

    // 1. Main dimension shaft point_a -> point_b
    if dist > 1e-4 {
        segs.push(Seg {
            p0: a,
            p1: b,
            core_half_w: 3.2,
            halo_half_w: 5.8,
            color: overlay.color,
        });
    }

    // 2. Perpendicular 3 mm end-ticks + 3D octahedral diamond markers at both endpoints
    for &pt in &[a, b] {
        // Perpendicular crossbars along u and v so end-ticks read cleanly from every camera preset.
        segs.push(Seg {
            p0: pt.sub(u.scale(tick_half)),
            p1: pt.add(u.scale(tick_half)),
            core_half_w: 2.6,
            halo_half_w: 5.0,
            color: overlay.color,
        });
        segs.push(Seg {
            p0: pt.sub(v.scale(tick_half)),
            p1: pt.add(v.scale(tick_half)),
            core_half_w: 2.6,
            halo_half_w: 5.0,
            color: overlay.color,
        });

        // Compact 3D diamond (12 octahedral edges) around the endpoint.
        let pd_p = pt.add(dir.scale(diamond_r));
        let pd_n = pt.sub(dir.scale(diamond_r));
        let pu_p = pt.add(u.scale(diamond_r));
        let pu_n = pt.sub(u.scale(diamond_r));
        let pv_p = pt.add(v.scale(diamond_r));
        let pv_n = pt.sub(v.scale(diamond_r));
        let diamond_edges = [
            (pd_p, pu_p),
            (pu_p, pd_n),
            (pd_n, pu_n),
            (pu_n, pd_p),
            (pd_p, pv_p),
            (pv_p, pd_n),
            (pd_n, pv_n),
            (pv_n, pd_p),
            (pu_p, pv_p),
            (pv_p, pu_n),
            (pu_n, pv_n),
            (pv_n, pu_p),
        ];
        for (e0, e1) in diamond_edges {
            segs.push(Seg {
                p0: e0,
                p1: e1,
                core_half_w: 2.1,
                halo_half_w: 4.2,
                color: diamond_col,
            });
        }
    }

    let mut out = Vec::with_capacity(segs.len() * 2 * 6 * CALIPER_VERTEX_FLOATS);
    let push_quad = |buf: &mut Vec<f32>, p0: Vec3, p1: Vec3, col: [f32; 4], half_w: f32| {
        let a_neg = [
            p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, col[0], col[1], col[2], col[3], half_w, -1.0,
        ];
        let a_pos = [
            p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, col[0], col[1], col[2], col[3], half_w, 1.0,
        ];
        let b_pos = [
            p1.x, p1.y, p1.z, p0.x, p0.y, p0.z, col[0], col[1], col[2], col[3], -half_w, 1.0,
        ];
        let b_neg = [
            p1.x, p1.y, p1.z, p0.x, p0.y, p0.z, col[0], col[1], col[2], col[3], -half_w, -1.0,
        ];
        buf.extend_from_slice(&a_neg);
        buf.extend_from_slice(&b_neg);
        buf.extend_from_slice(&b_pos);
        buf.extend_from_slice(&a_neg);
        buf.extend_from_slice(&b_pos);
        buf.extend_from_slice(&a_pos);
    };

    // Draw ALL dark contrast halos first so junctions never occlude the amber core strokes.
    for seg in &segs {
        push_quad(
            &mut out,
            seg.p0,
            seg.p1,
            overlay.halo_color,
            seg.halo_half_w,
        );
    }
    for seg in &segs {
        push_quad(&mut out, seg.p0, seg.p1, seg.color, seg.core_half_w);
    }

    out
}

/// Packs a colored CNC dexel stock preview mesh into `[f32; 13]` solid vertices with crisp flat
/// per-triangle normals and sequential `u32` indices for the existing PBR solid shader.
pub fn pack_cam_stock_geometry(overlay: &CamPreviewOverlay) -> (Vec<f32>, Vec<u32>) {
    let tri_count = overlay.stock_indices.len() / 3;
    let mut solid_floats = Vec::with_capacity(tri_count * 3 * SOLID_VERTEX_FLOATS);
    let mut indices = Vec::with_capacity(tri_count * 3);
    let mut next_v = 0u32;

    for tri in overlay.stock_indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= overlay.stock_positions.len()
            || i1 >= overlay.stock_positions.len()
            || i2 >= overlay.stock_positions.len()
        {
            continue;
        }
        let p0 = Vec3::from_array(overlay.stock_positions[i0]);
        let p1 = Vec3::from_array(overlay.stock_positions[i1]);
        let p2 = Vec3::from_array(overlay.stock_positions[i2]);
        let cross = p1.sub(p0).cross(p2.sub(p0));
        let n = if cross.len_sq() > 1e-10 {
            cross.normalize()
        } else {
            Vec3::Z
        };
        let fallback_col = [0.75, 0.83, 0.87];
        for (p, idx) in [(p0, i0), (p1, i1), (p2, i2)] {
            let c = overlay
                .stock_colors
                .get(idx)
                .copied()
                .unwrap_or(fallback_col);
            solid_floats.extend_from_slice(&[
                p.x, p.y, p.z, n.x, n.y, n.z, c[0], c[1], c[2], 1.0, 0.0, 0.0, 1.0,
            ]);
            indices.push(next_v);
            next_v += 1;
        }
    }

    (solid_floats, indices)
}

/// Packs 3D colored CNC toolpath segments `(start, end, rgb)` into screen-space-extruded
/// anti-aliased overlay quads (`CALIPER_VERTEX_FLOATS = 12`) rendered by the 3D overlay pipeline.
pub fn build_cam_toolpath_overlay_geometry(
    segments: &[([f32; 3], [f32; 3], [f32; 3])],
) -> Vec<f32> {
    let mut out = Vec::with_capacity(segments.len() * 6 * CALIPER_VERTEX_FLOATS);
    let half_w = 2.1f32;
    for &(a, b, rgb) in segments {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let dz = b[2] - a[2];
        if dx * dx + dy * dy + dz * dz < 1e-8 {
            continue;
        }
        let col = [rgb[0], rgb[1], rgb[2], 0.94];
        let a_neg = [
            a[0], a[1], a[2], b[0], b[1], b[2], col[0], col[1], col[2], col[3], half_w, -1.0,
        ];
        let a_pos = [
            a[0], a[1], a[2], b[0], b[1], b[2], col[0], col[1], col[2], col[3], half_w, 1.0,
        ];
        let b_pos = [
            b[0], b[1], b[2], a[0], a[1], a[2], col[0], col[1], col[2], col[3], -half_w, 1.0,
        ];
        let b_neg = [
            b[0], b[1], b[2], a[0], a[1], a[2], col[0], col[1], col[2], col[3], -half_w, -1.0,
        ];
        out.extend_from_slice(&a_neg);
        out.extend_from_slice(&b_neg);
        out.extend_from_slice(&b_pos);
        out.extend_from_slice(&a_neg);
        out.extend_from_slice(&b_pos);
        out.extend_from_slice(&a_pos);
    }
    out
}

/// Inputs packed into the 128-byte shader uniform block (`[f32; 32]`).
pub struct UniformParams {
    pub camera: OrbitCamera,
    pub aspect: f32,
    pub mode: crate::RenderMode,
    pub section_plane: Option<[f32; 4]>,
    pub accent_color: [f32; 3],
    pub is_light: bool,
    pub selected_face: Option<u32>,
    pub hovered_face: Option<u32>,
    pub grid_fade_radius: f32,
}

/// Packs the 128-byte uniform block (`[f32; 32]`) shared by solid and line passes.
pub fn pack_uniforms(p: &UniformParams) -> [f32; 32] {
    let vp = p.camera.view_proj(p.aspect).to_cols_array_2d();
    let eye = p.camera.eye();
    let mode_f = match p.mode {
        crate::RenderMode::Shaded => 0.0,
        crate::RenderMode::DfmOverhang => 1.0,
        crate::RenderMode::SpatialDiff => 2.0,
        crate::RenderMode::FeaStress => 3.0,
        crate::RenderMode::Thermal => 4.0,
        crate::RenderMode::FlowVelocity => 5.0,
        crate::RenderMode::ModalMode => 6.0,
        crate::RenderMode::TopoDensity => 7.0,
        crate::RenderMode::CamStock => 8.0,
        crate::RenderMode::MetrologyDev => 9.0,
        crate::RenderMode::MoldFill => 10.0,
        crate::RenderMode::OpticsRf => 11.0,
        crate::RenderMode::EmField => 12.0,
        crate::RenderMode::MpmDamage => 13.0,
        crate::RenderMode::MultiphaseSeal => 14.0,
        crate::RenderMode::BatteryThermal => 15.0,
        crate::RenderMode::CompressibleMach => 16.0,
        crate::RenderMode::DurabilityRisk => 17.0,
        crate::RenderMode::SafetyCompliance => 18.0,
        crate::RenderMode::EnvCorrosion => 19.0,
        crate::RenderMode::MetalFabRisk => 20.0,
        crate::RenderMode::BuckleWhirl => 21.0,
        crate::RenderMode::TribologyContact => 22.0,
        crate::RenderMode::OrbitalRadiation => 23.0,
        crate::RenderMode::MagneticPlasma => 24.0,
    };
    let sp = p.section_plane.unwrap_or([0.0, 0.0, 0.0, 0.0]);
    let sel_f = p.selected_face.map(|id| id as f32).unwrap_or(0.0);
    let hov_f = p.hovered_face.map(|id| id as f32).unwrap_or(0.0);
    let ambient_boost = if p.is_light { 0.30 } else { 0.15 };

    let mut out = [0.0f32; 32];
    for c in 0..4 {
        out[c * 4..c * 4 + 4].copy_from_slice(&vp[c]);
    }
    out[16..20].copy_from_slice(&[eye.x, eye.y, eye.z, mode_f]);
    out[20..24].copy_from_slice(&sp);
    out[24..28].copy_from_slice(&[
        p.accent_color[0],
        p.accent_color[1],
        p.accent_color[2],
        if p.is_light { 1.0 } else { 0.0 },
    ]);
    out[28..32].copy_from_slice(&[sel_f, hov_f, ambient_boost, p.grid_fade_radius]);
    out
}

/// Sector shell uses the existing alpha-blended overlay pipeline. With width zero,
/// a vertex is projected exactly at its world position, without a line extrusion.
pub(crate) fn analysis_overlay(p: &crate::engine::DrawParams<'_>) -> Vec<f32> {
    let mut out = Vec::new();
    if p.mode == crate::RenderMode::OpticsRf {
        if let Some(cone) = p.clearance_cone {
            let w = cone.axis.normalize();
            let u = w
                .cross(if w.z.abs() < 0.95 { Vec3::Z } else { Vec3::X })
                .normalize();
            let v = w.cross(u);
            let point = |i: usize, j: usize| {
                let (s, c) = (std::f32::consts::TAU * i as f32 / 48.).sin_cos();
                let (r, z) = (cone.fov_deg.to_radians() * j as f32 / 24.).sin_cos();
                cone.origin.add(
                    w.scale(z)
                        .add(u.scale(r * c))
                        .add(v.scale(r * s))
                        .scale(cone.radius_mm),
                )
            };
            let mut triangle = |a: Vec3, b: Vec3, c: Vec3| {
                for x in [a, b, c] {
                    out.extend_from_slice(&[
                        x.x, x.y, x.z, x.x, x.y, x.z, 0.12, 0.78, 1., 0.105, 0., 0.,
                    ]);
                }
            };
            for i in 0..48 {
                for j in 0..12 {
                    let a = point(i, j);
                    let b = point(i + 1, j);
                    let c = point(i + 1, j + 1);
                    let d = point(i, j + 1);
                    triangle(a, b, c);
                    triangle(a, c, d);
                }
                triangle(cone.origin, point(i, 12), point(i + 1, 12));
            }
        }
        let mut lines = build_cam_toolpath_overlay_geometry(p.rays);
        for vertex in lines.as_chunks_mut::<CALIPER_VERTEX_FLOATS>().0 {
            vertex[9] = 0.58;
            vertex[10] *= 0.65;
        }
        out.extend(lines);
    }
    if let Some(m) = p.caliper {
        out.extend(build_caliper_overlay_geometry(
            &CaliperOverlayLine::from_measurement(m),
        ));
    }
    out
}

pub(crate) fn include_clearance(
    bounds: &mut Aabb,
    rays: &[crate::RaySegment],
    cone: Option<crate::ClearanceCone>,
) {
    for &(a, b, _) in rays {
        bounds.include_point(Vec3::from_array(a));
        bounds.include_point(Vec3::from_array(b));
    }
    if let Some(c) = cone {
        let r = Vec3::from_array([c.radius_mm; 3]);
        bounds.include_point(c.origin.add(r));
        bounds.include_point(c.origin.sub(r));
    }
}
