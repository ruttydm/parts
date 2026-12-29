use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

/// 2D vector in millimeters on a planar sketch frame.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Vec2 {
    pub x: f32,
    pub y: f32,
}

impl Vec2 {
    pub const ZERO: Self = Self { x: 0.0, y: 0.0 };
    pub const X: Self = Self { x: 1.0, y: 0.0 };
    pub const Y: Self = Self { x: 0.0, y: 1.0 };

    #[inline]
    pub const fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y)
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y)
    }

    #[inline]
    pub fn scale(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s)
    }

    #[inline]
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y
    }

    #[inline]
    pub fn cross(self, o: Self) -> f32 {
        self.x * o.y - self.y * o.x
    }

    #[inline]
    pub fn len_sq(self) -> f32 {
        self.dot(self)
    }

    #[inline]
    pub fn len(self) -> f32 {
        self.len_sq().sqrt()
    }

    #[inline]
    pub fn dist(self, o: Self) -> f32 {
        self.sub(o).len()
    }

    #[inline]
    pub fn normalize(self) -> Self {
        let l = self.len();
        if l > 1e-7 {
            self.scale(1.0 / l)
        } else {
            Self::X
        }
    }

    /// Rotate 90 degrees CCW.
    #[inline]
    pub fn perp(self) -> Self {
        Self::new(-self.y, self.x)
    }

    #[inline]
    pub fn rotate(self, rad: f32) -> Self {
        let (s, c) = rad.sin_cos();
        Self::new(self.x * c - self.y * s, self.x * s + self.y * c)
    }

    #[inline]
    pub fn min(self, o: Self) -> Self {
        Self::new(self.x.min(o.x), self.y.min(o.y))
    }

    #[inline]
    pub fn max(self, o: Self) -> Self {
        Self::new(self.x.max(o.x), self.y.max(o.y))
    }
}

/// Exact analytic classification of a 2D closed contour so extrusions emit true
/// analytic `Cylinder` faces & STEP `CIRCLE` curves rather than faceted approximations.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ContourKind {
    Polygon,
    Circle {
        center: Vec2,
        radius: f32,
    },
    RoundedRect {
        center: Vec2,
        w: f32,
        h: f32,
        r: f32,
        angle_rad: f32,
    },
    Slot {
        center: Vec2,
        len: f32,
        w: f32,
        angle_rad: f32,
    },
}

/// Closed 2D contour (CCW for outer boundary, CW for interior holes).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Contour2D {
    pub points: Vec<Vec2>,
    pub kind: ContourKind,
    pub name: Option<String>,
}

impl Contour2D {
    pub fn polygon(pts: &[Vec2]) -> Self {
        let clean = clean_loop(pts);
        Self {
            points: clean,
            kind: ContourKind::Polygon,
            name: None,
        }
    }

    pub fn circle(center: Vec2, radius: f32) -> Self {
        let r = radius.max(1e-4);
        let segs = 48usize;
        let pts = (0..segs)
            .map(|i| {
                let a = (i as f32 / segs as f32) * TAU;
                Vec2::new(center.x + r * a.cos(), center.y + r * a.sin())
            })
            .collect();
        Self {
            points: pts,
            kind: ContourKind::Circle { center, radius: r },
            name: None,
        }
    }

    pub fn rect(center: Vec2, w: f32, h: f32) -> Self {
        let hw = (w * 0.5).max(1e-4);
        let hh = (h * 0.5).max(1e-4);
        Self {
            points: vec![
                Vec2::new(center.x - hw, center.y - hh),
                Vec2::new(center.x + hw, center.y - hh),
                Vec2::new(center.x + hw, center.y + hh),
                Vec2::new(center.x - hw, center.y + hh),
            ],
            kind: ContourKind::Polygon,
            name: None,
        }
    }

    pub fn rounded_rect(center: Vec2, w: f32, h: f32, r: f32) -> Self {
        let w = w.max(1e-3);
        let h = h.max(1e-3);
        let max_r = (w.min(h) * 0.5) - 1e-3;
        let r = r.clamp(0.0, max_r.max(0.0));
        if r < 1e-4 {
            return Self::rect(center, w, h);
        }
        let pts = sample_rounded_rect(center, w, h, r, 0.0, 8);
        Self {
            points: pts,
            kind: ContourKind::RoundedRect {
                center,
                w,
                h,
                r,
                angle_rad: 0.0,
            },
            name: None,
        }
    }

    pub fn slot(center: Vec2, len: f32, w: f32) -> Self {
        let w = w.max(1e-3);
        let len = len.max(w);
        if (len - w).abs() < 1e-4 {
            return Self::circle(center, w * 0.5);
        }
        let pts = sample_slot(center, len, w, 0.0, 16);
        Self {
            points: pts,
            kind: ContourKind::Slot {
                center,
                len,
                w,
                angle_rad: 0.0,
            },
            name: None,
        }
    }

    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }

    pub fn signed_area(&self) -> f32 {
        signed_area_2d(&self.points)
    }

    pub fn is_ccw(&self) -> bool {
        self.signed_area() >= 0.0
    }

    pub fn ensure_ccw(mut self) -> Self {
        if self.signed_area() < 0.0 {
            self.points.reverse();
        }
        self
    }

    pub fn ensure_cw(mut self) -> Self {
        if self.signed_area() > 0.0 {
            self.points.reverse();
        }
        self
    }

    pub fn bounds(&self) -> (Vec2, Vec2) {
        let mut mn = Vec2::new(f32::INFINITY, f32::INFINITY);
        let mut mx = Vec2::new(f32::NEG_INFINITY, f32::NEG_INFINITY);
        for &p in &self.points {
            mn = mn.min(p);
            mx = mx.max(p);
        }
        (mn, mx)
    }

    pub fn contains_point(&self, p: Vec2) -> bool {
        point_in_loop_f64((p.x as f64, p.y as f64), &self.points)
    }

    pub fn translate(&self, dx: f32, dy: f32) -> Self {
        let d = Vec2::new(dx, dy);
        let points = self.points.iter().map(|&p| p.add(d)).collect();
        let kind = match self.kind {
            ContourKind::Polygon => ContourKind::Polygon,
            ContourKind::Circle { center, radius } => ContourKind::Circle {
                center: center.add(d),
                radius,
            },
            ContourKind::RoundedRect {
                center,
                w,
                h,
                r,
                angle_rad,
            } => ContourKind::RoundedRect {
                center: center.add(d),
                w,
                h,
                r,
                angle_rad,
            },
            ContourKind::Slot {
                center,
                len,
                w,
                angle_rad,
            } => ContourKind::Slot {
                center: center.add(d),
                len,
                w,
                angle_rad,
            },
        };
        Self {
            points,
            kind,
            name: self.name.clone(),
        }
    }

    pub fn rotate(&self, deg: f32) -> Self {
        let rad = deg.to_radians();
        let points = self.points.iter().map(|&p| p.rotate(rad)).collect();
        let kind = match self.kind {
            ContourKind::Polygon => ContourKind::Polygon,
            ContourKind::Circle { center, radius } => ContourKind::Circle {
                center: center.rotate(rad),
                radius,
            },
            ContourKind::RoundedRect {
                center,
                w,
                h,
                r,
                angle_rad,
            } => ContourKind::RoundedRect {
                center: center.rotate(rad),
                w,
                h,
                r,
                angle_rad: angle_rad + rad,
            },
            ContourKind::Slot {
                center,
                len,
                w,
                angle_rad,
            } => ContourKind::Slot {
                center: center.rotate(rad),
                len,
                w,
                angle_rad: angle_rad + rad,
            },
        };
        Self {
            points,
            kind,
            name: self.name.clone(),
        }
    }

    /// Offset contour outward (`delta > 0`) or inward (`delta < 0`), preserving analytic kinds.
    pub fn offset(&self, delta: f32) -> Self {
        let was_cw = !self.is_ccw();
        let mut out = match self.kind {
            ContourKind::Circle { center, radius } => {
                let nr = (radius + delta).max(0.05);
                Self::circle(center, nr)
            }
            ContourKind::RoundedRect {
                center,
                w,
                h,
                r,
                angle_rad,
            } => {
                let nw = (w + 2.0 * delta).max(0.1);
                let nh = (h + 2.0 * delta).max(0.1);
                let nr = (r + delta).clamp(0.0, (nw.min(nh) * 0.5) - 1e-3);
                if nr < 1e-4 {
                    let mut c = Self::rect(Vec2::ZERO, nw, nh).rotate(angle_rad.to_degrees());
                    c = c.translate(center.x, center.y);
                    c
                } else {
                    let pts = sample_rounded_rect(center, nw, nh, nr, angle_rad, 8);
                    Self {
                        points: pts,
                        kind: ContourKind::RoundedRect {
                            center,
                            w: nw,
                            h: nh,
                            r: nr,
                            angle_rad,
                        },
                        name: None,
                    }
                }
            }
            ContourKind::Slot {
                center,
                len,
                w,
                angle_rad,
            } => {
                let nw = (w + 2.0 * delta).max(0.1);
                let nlen = (len + 2.0 * delta).max(nw);
                if (nlen - nw).abs() < 1e-4 {
                    Self::circle(center, nw * 0.5)
                } else {
                    let pts = sample_slot(center, nlen, nw, angle_rad, 16);
                    Self {
                        points: pts,
                        kind: ContourKind::Slot {
                            center,
                            len: nlen,
                            w: nw,
                            angle_rad,
                        },
                        name: None,
                    }
                }
            }
            ContourKind::Polygon => {
                let ccw = if was_cw {
                    let mut r = self.points.clone();
                    r.reverse();
                    r
                } else {
                    self.points.clone()
                };
                let off = offset_polygon_ccw(&ccw, delta);
                Self {
                    points: off,
                    kind: ContourKind::Polygon,
                    name: None,
                }
            }
        };
        out.name = self.name.clone();
        if was_cw {
            out = out.ensure_cw();
        } else {
            out = out.ensure_ccw();
        }
        out
    }
}

/// 2D planar sketch profile consisting of one CCW outer contour and zero or more CW hole contours.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Profile2D {
    pub outer: Contour2D,
    pub holes: Vec<Contour2D>,
}

impl Profile2D {
    pub fn rect(w: f32, h: f32) -> Self {
        Self {
            outer: Contour2D::rect(Vec2::ZERO, w, h).ensure_ccw(),
            holes: Vec::new(),
        }
    }

    pub fn rounded_rect(w: f32, h: f32, r: f32) -> Self {
        Self {
            outer: Contour2D::rounded_rect(Vec2::ZERO, w, h, r).ensure_ccw(),
            holes: Vec::new(),
        }
    }

    pub fn circle(d: f32) -> Self {
        Self {
            outer: Contour2D::circle(Vec2::ZERO, d * 0.5).ensure_ccw(),
            holes: Vec::new(),
        }
    }

    pub fn slot(len: f32, w: f32) -> Self {
        Self {
            outer: Contour2D::slot(Vec2::ZERO, len, w).ensure_ccw(),
            holes: Vec::new(),
        }
    }

    pub fn polygon(pts: &[Vec2]) -> Self {
        Self {
            outer: Contour2D::polygon(pts).ensure_ccw(),
            holes: Vec::new(),
        }
    }

    /// C-shaped clamp jaw profile centered horizontally:
    /// jaw opening height `opening`, jaw reach `depth`, uniform wall `wall`.
    pub fn c_jaw(opening: f32, depth: f32, wall: f32) -> Self {
        let opening = opening.max(1.0);
        let depth = depth.max(1.0);
        let wall = wall.max(0.5);
        let x0 = -depth;
        let x1 = wall;
        let y0 = 0.0;
        let y1 = wall;
        let y2 = wall + opening;
        let y3 = 2.0 * wall + opening;
        Self::polygon(&[
            Vec2::new(x0, y0),
            Vec2::new(x1, y0),
            Vec2::new(x1, y3),
            Vec2::new(x0, y3),
            Vec2::new(x0, y2),
            Vec2::new(0.0, y2),
            Vec2::new(0.0, y1),
            Vec2::new(x0, y1),
        ])
    }

    /// Pillow-block arch profile sitting on `y = 0`:
    /// base width `width`, straight side height `straight_h`, semicircular top of `outer_r`.
    pub fn arch_profile(width: f32, straight_h: f32, outer_r: f32) -> Self {
        let r = outer_r.max(1.0);
        let hw = (width * 0.5).max(r);
        let sh = straight_h.max(1.0);
        let mut pts = Vec::with_capacity(28);
        pts.push(Vec2::new(-hw, 0.0));
        pts.push(Vec2::new(hw, 0.0));
        if hw > r + 1e-3 {
            let base_h = (sh * 0.35).clamp(2.0, sh - 0.5);
            pts.push(Vec2::new(hw, base_h));
            pts.push(Vec2::new(r, base_h));
        }
        let segs = 24usize;
        for i in 0..=segs {
            let a = PI * (i as f32 / segs as f32);
            pts.push(Vec2::new(r * a.cos(), sh + r * a.sin()));
        }
        if hw > r + 1e-3 {
            let base_h = (sh * 0.35).clamp(2.0, sh - 0.5);
            pts.push(Vec2::new(-r, base_h));
            pts.push(Vec2::new(-hw, base_h));
        }
        Self::polygon(&pts)
    }

    pub fn with_hole(mut self, hole: Contour2D) -> Self {
        self.holes.push(hole.ensure_cw());
        self
    }

    pub fn translate(&self, dx: f32, dy: f32) -> Self {
        Self {
            outer: self.outer.translate(dx, dy),
            holes: self.holes.iter().map(|h| h.translate(dx, dy)).collect(),
        }
    }

    pub fn rotate(&self, deg: f32) -> Self {
        Self {
            outer: self.outer.rotate(deg),
            holes: self.holes.iter().map(|h| h.rotate(deg)).collect(),
        }
    }

    pub fn offset(&self, delta: f32) -> Self {
        Self {
            outer: self.outer.offset(delta).ensure_ccw(),
            holes: self
                .holes
                .iter()
                .map(|h| h.offset(-delta).ensure_cw())
                .collect(),
        }
    }

    /// Round all sharp corners of the outer contour by radius `r`.
    /// Recognizes axis-aligned rectangles and upgrades them to exact `ContourKind::RoundedRect`!
    pub fn round_corners(&self, r: f32) -> Self {
        if r <= 1e-4 {
            return self.clone();
        }
        if let Some((center, w, h)) = detect_axis_aligned_rect(&self.outer) {
            return Self {
                outer: Contour2D::rounded_rect(center, w, h, r).ensure_ccw(),
                holes: self.holes.clone(),
            };
        }
        let rounded = round_polygon_corners(&self.outer.points, r, 6);
        Self {
            outer: Contour2D {
                points: rounded,
                kind: ContourKind::Polygon,
                name: self.outer.name.clone(),
            }
            .ensure_ccw(),
            holes: self.holes.clone(),
        }
    }

    /// Chamfer all sharp corners of the outer contour by setback `d`.
    pub fn chamfer_corners(&self, d: f32) -> Self {
        if d <= 1e-4 {
            return self.clone();
        }
        let chamfered = chamfer_polygon_corners(&self.outer.points, d);
        Self {
            outer: Contour2D {
                points: chamfered,
                kind: ContourKind::Polygon,
                name: self.outer.name.clone(),
            }
            .ensure_ccw(),
            holes: self.holes.clone(),
        }
    }

    pub fn area(&self) -> f32 {
        let mut a = self.outer.signed_area().abs();
        for h in &self.holes {
            a -= h.signed_area().abs();
        }
        a.max(0.0)
    }

    pub fn contains_point(&self, p: Vec2) -> bool {
        if !self.outer.contains_point(p) {
            return false;
        }
        for h in &self.holes {
            if h.contains_point(p) {
                return false;
            }
        }
        true
    }

    pub fn union_2d(&self, other: &Profile2D) -> Profile2D {
        union_2d(self, other)
    }

    pub fn subtract_2d(&self, other: &Profile2D) -> Profile2D {
        subtract_2d(self, other)
    }

    pub fn intersect_2d(&self, other: &Profile2D) -> Profile2D {
        intersect_2d(self, other)
    }
}

/// Exact 2D boolean union of two planar profiles (`A ∪ B`).
pub fn union_2d(a: &Profile2D, b: &Profile2D) -> Profile2D {
    boolean_2d(a, b, BoolOp2D::Union)
}

/// Exact 2D boolean subtraction (`A \ B`).
/// When `b.outer` lies strictly inside `a.outer` without crossing `a`'s boundary or existing holes,
/// preserves `b.outer`'s exact `ContourKind` (e.g. `Circle`, `Slot`, `RoundedRect`) as a hole so
/// downstream 3D extrusion emits true analytic cylindrical hole faces!
pub fn subtract_2d(a: &Profile2D, b: &Profile2D) -> Profile2D {
    // Fast exact analytic hole path: B is strictly inside A's outer boundary and disjoint from A's holes
    if b.holes.is_empty()
        && contour_strictly_inside(&b.outer, &a.outer)
        && a.holes
            .iter()
            .all(|h| contours_strictly_disjoint(&b.outer, h))
    {
        let mut out = a.clone();
        out.holes.push(b.outer.clone().ensure_cw());
        return out;
    }
    boolean_2d(a, b, BoolOp2D::Subtract)
}

/// Exact 2D boolean intersection (`A ∩ B`).
pub fn intersect_2d(a: &Profile2D, b: &Profile2D) -> Profile2D {
    boolean_2d(a, b, BoolOp2D::Intersect)
}

// ============================================================================
// Hole-Aware Planar 2D Triangulation (Eberly Bridge + Ear-Clipping)
// ============================================================================

/// Triangulate a CCW outer polygon with zero or more CW holes into CCW triangles.
/// Uses exact vertex coordinates from the inputs so shared boundary edges stitch watertightly.
pub fn triangulate_polygon_with_holes(outer: &[Vec2], holes: &[Vec<Vec2>]) -> Vec<[Vec2; 3]> {
    if outer.len() < 3 {
        return Vec::new();
    }

    // Build unified vertex list so every triangle references exact input Vec2 coordinates
    let mut verts: Vec<Vec2> = outer.to_vec();
    let mut poly: Vec<usize> = (0..outer.len()).collect();

    if signed_area_indices(&verts, &poly) < 0.0 {
        poly.reverse();
    }

    // Prepare holes sorted by rightmost vertex (max x descending)
    let mut hole_loops: Vec<(f64, usize, Vec<usize>)> = Vec::with_capacity(holes.len());
    for h in holes {
        if h.len() < 3 {
            continue;
        }
        let start = verts.len();
        verts.extend_from_slice(h);
        let mut h_idx: Vec<usize> = (start..start + h.len()).collect();
        if signed_area_indices(&verts, &h_idx) > 0.0 {
            h_idx.reverse(); // holes must be CW
        }
        let (max_pos, max_x) = h_idx
            .iter()
            .enumerate()
            .max_by(|(_, ia), (_, ib)| {
                verts[**ia]
                    .x
                    .total_cmp(&verts[**ib].x)
                    .then_with(|| verts[**ia].y.total_cmp(&verts[**ib].y))
            })
            .map(|(pos, idx)| (pos, verts[*idx].x as f64))
            .unwrap();
        hole_loops.push((max_x, max_pos, h_idx));
    }

    hole_loops.sort_by(|a, b| b.0.total_cmp(&a.0));

    // Splice each hole into `poly` via a guaranteed mutually-visible bridge edge
    for (_, m_pos, h_idx) in hole_loops {
        let m_vid = h_idx[m_pos];
        let m_pt = (verts[m_vid].x as f64, verts[m_vid].y as f64);

        if let Some(bridge_poly_pos) = find_visible_bridge_vertex(&verts, &poly, m_pt) {
            let mut merged = Vec::with_capacity(poly.len() + h_idx.len() + 2);
            merged.extend_from_slice(&poly[..=bridge_poly_pos]);
            for k in 0..h_idx.len() {
                merged.push(h_idx[(m_pos + k) % h_idx.len()]);
            }
            merged.push(m_vid);
            merged.push(poly[bridge_poly_pos]);
            merged.extend_from_slice(&poly[bridge_poly_pos + 1..]);
            poly = merged;
        }
    }

    ear_clip_indexed(&verts, &poly)
}

fn find_visible_bridge_vertex(verts: &[Vec2], poly: &[usize], m: (f64, f64)) -> Option<usize> {
    let n = poly.len();
    let mut best_x = f64::INFINITY;
    let mut best_edge: Option<(usize, usize, (f64, f64))> = None;

    for i in 0..n {
        let j = (i + 1) % n;
        let a = (verts[poly[i]].x as f64, verts[poly[i]].y as f64);
        let b = (verts[poly[j]].x as f64, verts[poly[j]].y as f64);

        // For a CCW polygon, an edge directly visible to the right of M must travel upward
        // (interior lies to its left): a.1 <= m.1 <= b.1 with b.1 > a.1.
        if b.1 <= a.1 + 1e-12 {
            continue;
        }
        if m.1 < a.1 - 1e-9 || m.1 > b.1 + 1e-9 {
            continue;
        }
        let t = ((m.1 - a.1) / (b.1 - a.1)).clamp(0.0, 1.0);
        let ix = a.0 + t * (b.0 - a.0);
        if ix >= m.0 - 1e-9 && ix < best_x - 1e-9 {
            best_x = ix;
            best_edge = Some((i, j, (ix, m.1)));
        }
    }

    let (ei, ej, hit_pt) = best_edge?;
    let a = (verts[poly[ei]].x as f64, verts[poly[ei]].y as f64);
    let b = (verts[poly[ej]].x as f64, verts[poly[ej]].y as f64);

    let in_cone_at = |pos: usize, target: (f64, f64)| -> bool {
        let prev = poly[(pos + n - 1) % n];
        let curr = poly[pos];
        let next = poly[(pos + 1) % n];
        let vp = (verts[prev].x as f64, verts[prev].y as f64);
        let vc = (verts[curr].x as f64, verts[curr].y as f64);
        let vn = (verts[next].x as f64, verts[next].y as f64);
        let turn = cross2_f64(vp, vc, vn);
        if turn >= -1e-10 {
            // Convex or straight corner: interior is left of both incident edges
            cross2_f64(vp, vc, target) >= -1e-9 && cross2_f64(vc, vn, target) >= -1e-9
        } else {
            // Reflex corner: interior is everything NOT strictly in the exterior wedge
            !(cross2_f64(vp, vc, target) < -1e-9 && cross2_f64(vc, vn, target) < -1e-9)
        }
    };

    // Helper: pick an occurrence of vertex `vid` in `poly` whose local cone contains `m`
    let pick_cone_occurrence = |fallback_pos: usize| -> usize {
        if in_cone_at(fallback_pos, m) {
            return fallback_pos;
        }
        let target_vid = poly[fallback_pos];
        for (pos, &vid) in poly.iter().enumerate() {
            if vid == target_vid && in_cone_at(pos, m) {
                return pos;
            }
        }
        fallback_pos
    };

    // If hit is directly on an endpoint, that vertex is directly visible!
    if (hit_pt.0 - a.0).hypot(hit_pt.1 - a.1) < 1e-7 {
        return Some(pick_cone_occurrence(ei));
    }
    if (hit_pt.0 - b.0).hypot(hit_pt.1 - b.1) < 1e-7 {
        return Some(pick_cone_occurrence(ej));
    }

    // Pick endpoint with larger X as candidate P (tiebreak closer in Y to m.1!)
    let p_pos = if (a.0 - b.0).abs() < 1e-6 {
        if (a.1 - m.1).abs() <= (b.1 - m.1).abs() {
            ei
        } else {
            ej
        }
    } else if a.0 > b.0 {
        ei
    } else {
        ej
    };
    let p_pt = (verts[poly[p_pos]].x as f64, verts[poly[p_pos]].y as f64);

    // Search all reflex vertex occurrences of `poly` strictly inside triangle (m, hit_pt, p_pt)
    // whose local interior cone faces `m`!
    let mut best_pos = pick_cone_occurrence(p_pos);
    let mut best_angle = f64::INFINITY;
    let mut best_dist = f64::INFINITY;

    for idx in 0..n {
        if poly[idx] == poly[p_pos] {
            continue;
        }
        let prev = poly[(idx + n - 1) % n];
        let curr = poly[idx];
        let next = poly[(idx + 1) % n];
        let vp = (verts[prev].x as f64, verts[prev].y as f64);
        let vc = (verts[curr].x as f64, verts[curr].y as f64);
        let vn = (verts[next].x as f64, verts[next].y as f64);

        // Reflex check in CCW polygon: cross(prev->curr, curr->next) < 0
        if cross2_f64(vp, vc, vn) >= 1e-10 {
            continue;
        }
        if !in_cone_at(idx, m) {
            continue;
        }
        if point_in_tri_unordered_f64(vc, m, hit_pt, p_pt) {
            let dx = vc.0 - m.0;
            let dy = vc.1 - m.1;
            let dist = dx.hypot(dy);
            if dist < 1e-9 {
                continue;
            }
            let ang = dy.abs().atan2(dx.max(0.0));
            if ang < best_angle - 1e-9 || ((ang - best_angle).abs() <= 1e-9 && dist < best_dist) {
                best_angle = ang;
                best_dist = dist;
                best_pos = idx;
            }
        }
    }

    Some(best_pos)
}

fn ear_clip_indexed(verts: &[Vec2], loop_idx: &[usize]) -> Vec<[Vec2; 3]> {
    let mut poly = loop_idx.to_vec();
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    let mut tris = Vec::with_capacity(n.saturating_sub(2));
    let mut guard = 0usize;
    let max_iter = n * n * 2 + 64;

    while poly.len() > 3 && guard < max_iter {
        guard += 1;
        let m = poly.len();
        let mut clipped = false;

        // First drop zero-length consecutive duplicates or backtrack spikes (A -> B -> A)
        let mut cleaned_spike = false;
        for i in 0..m {
            let ip = poly[(i + m - 1) % m];
            let ic = poly[i];
            let inx = poly[(i + 1) % m];
            if ic == inx || ip == inx {
                poly.remove(i);
                cleaned_spike = true;
                break;
            }
        }
        if cleaned_spike {
            continue;
        }

        for i in 0..m {
            let ip = poly[(i + m - 1) % m];
            let ic = poly[i];
            let inx = poly[(i + 1) % m];
            let a = (verts[ip].x as f64, verts[ip].y as f64);
            let b = (verts[ic].x as f64, verts[ic].y as f64);
            let c = (verts[inx].x as f64, verts[inx].y as f64);
            if cross2_f64(a, b, c) <= 1e-10 {
                continue;
            }
            let mut inside = false;
            for &k in &poly {
                if k == ip || k == ic || k == inx {
                    continue;
                }
                let p = (verts[k].x as f64, verts[k].y as f64);
                // Ignore vertices coincident with triangle corners (from hole bridges)
                if (p.0 - a.0).hypot(p.1 - a.1) < 1e-8
                    || (p.0 - b.0).hypot(p.1 - b.1) < 1e-8
                    || (p.0 - c.0).hypot(p.1 - c.1) < 1e-8
                {
                    continue;
                }
                if point_in_tri_ccw_f64(p, a, b, c) {
                    inside = true;
                    break;
                }
            }
            if !inside {
                tris.push([verts[ip], verts[ic], verts[inx]]);
                poly.remove(i);
                clipped = true;
                break;
            }
        }

        if !clipped {
            // Relax tolerance on collinear/near-degenerate ear
            let mut best = None;
            let mut best_area = -1.0f64;
            for i in 0..m {
                let ip = poly[(i + m - 1) % m];
                let ic = poly[i];
                let inx = poly[(i + 1) % m];
                let a = (verts[ip].x as f64, verts[ip].y as f64);
                let b = (verts[ic].x as f64, verts[ic].y as f64);
                let c = (verts[inx].x as f64, verts[inx].y as f64);
                let area = cross2_f64(a, b, c);
                if area > best_area {
                    best_area = area;
                    best = Some(i);
                }
            }
            if let Some(i) = best {
                let ip = poly[(i + m - 1) % m];
                let ic = poly[i];
                let inx = poly[(i + 1) % m];
                if best_area > 1e-10 {
                    tris.push([verts[ip], verts[ic], verts[inx]]);
                }
                poly.remove(i);
            } else {
                break;
            }
        }
    }

    if poly.len() == 3 {
        let a = (verts[poly[0]].x as f64, verts[poly[0]].y as f64);
        let b = (verts[poly[1]].x as f64, verts[poly[1]].y as f64);
        let c = (verts[poly[2]].x as f64, verts[poly[2]].y as f64);
        if cross2_f64(a, b, c) > 1e-10 {
            tris.push([verts[poly[0]], verts[poly[1]], verts[poly[2]]]);
        }
    }

    tris
}

// ============================================================================
// Exact 2D Boolean Engine (Planar Segment Arrangement + Winding Classification)
// ============================================================================

#[derive(Clone, Copy)]
enum BoolOp2D {
    Union,
    Subtract,
    Intersect,
}

type Pt64 = (f64, f64);
type QKey = (i64, i64);

const Q2D: f64 = 100_000.0; // 10 nm grid for exact segment splitting

#[inline]
fn quant2d(p: Pt64) -> QKey {
    ((p.0 * Q2D).round() as i64, (p.1 * Q2D).round() as i64)
}

fn boolean_2d(a: &Profile2D, b: &Profile2D, op: BoolOp2D) -> Profile2D {
    // Collect all boundary segments from A and B
    let mut raw_segs: Vec<(Pt64, Pt64)> = Vec::new();
    let push_loop = |segs: &mut Vec<(Pt64, Pt64)>, pts: &[Vec2]| {
        let n = pts.len();
        for i in 0..n {
            let p0 = (pts[i].x as f64, pts[i].y as f64);
            let p1 = (pts[(i + 1) % n].x as f64, pts[(i + 1) % n].y as f64);
            if (p1.0 - p0.0).hypot(p1.1 - p0.1) > 1e-7 {
                segs.push((p0, p1));
            }
        }
    };

    push_loop(&mut raw_segs, &a.outer.points);
    for h in &a.holes {
        push_loop(&mut raw_segs, &h.points);
    }
    push_loop(&mut raw_segs, &b.outer.points);
    for h in &b.holes {
        push_loop(&mut raw_segs, &h.points);
    }

    // Track exact analytic holes that don't intersect any boundary of the other operand
    let mut preserved_analytic_holes: Vec<Contour2D> = Vec::new();
    let test_preserved = |c: &Contour2D, other: &Profile2D, keep_if_in_other: bool| -> bool {
        if matches!(c.kind, ContourKind::Polygon) {
            return false;
        }
        if contours_intersect(&c.points, &other.outer.points)
            || other
                .holes
                .iter()
                .any(|oh| contours_intersect(&c.points, &oh.points))
        {
            return false;
        }
        let sample = c.points[0];
        let in_other = other.contains_point(sample);
        in_other == keep_if_in_other
    };

    match op {
        BoolOp2D::Subtract => {
            for h in &a.holes {
                if test_preserved(h, b, false) {
                    preserved_analytic_holes.push(h.clone().ensure_cw());
                }
            }
            if test_preserved(&b.outer, a, true) {
                preserved_analytic_holes.push(b.outer.clone().ensure_cw());
            }
        }
        BoolOp2D::Union => {
            for h in &a.holes {
                if test_preserved(h, b, false) {
                    preserved_analytic_holes.push(h.clone().ensure_cw());
                }
            }
            for h in &b.holes {
                if test_preserved(h, a, false) {
                    preserved_analytic_holes.push(h.clone().ensure_cw());
                }
            }
        }
        BoolOp2D::Intersect => {
            for h in &a.holes {
                if test_preserved(h, b, true) {
                    preserved_analytic_holes.push(h.clone().ensure_cw());
                }
            }
            for h in &b.holes {
                if test_preserved(h, a, true) {
                    preserved_analytic_holes.push(h.clone().ensure_cw());
                }
            }
        }
    }

    // Compute all pairwise split parameters for every segment
    let ns = raw_segs.len();
    let mut splits: Vec<Vec<f64>> = vec![vec![0.0, 1.0]; ns];

    for i in 0..ns {
        let (a0, a1) = raw_segs[i];
        let a_min_x = a0.0.min(a1.0) - 1e-6;
        let a_max_x = a0.0.max(a1.0) + 1e-6;
        let a_min_y = a0.1.min(a1.1) - 1e-6;
        let a_max_y = a0.1.max(a1.1) + 1e-6;

        for j in (i + 1)..ns {
            let (b0, b1) = raw_segs[j];
            if b0.0.max(b1.0) < a_min_x
                || b0.0.min(b1.0) > a_max_x
                || b0.1.max(b1.1) < a_min_y
                || b0.1.min(b1.1) > a_max_y
            {
                continue;
            }
            let (ta_list, tb_list) = segment_split_params(a0, a1, b0, b1);
            for t in ta_list {
                if t > 1e-7 && t < 1.0 - 1e-7 {
                    splits[i].push(t);
                }
            }
            for t in tb_list {
                if t > 1e-7 && t < 1.0 - 1e-7 {
                    splits[j].push(t);
                }
            }
        }
    }

    // Collect deduplicated undirected sub-segments in deterministic BTreeMap order
    let mut unique_edges: BTreeMap<(QKey, QKey), (Pt64, Pt64)> = BTreeMap::new();
    for (i, &(p0, p1)) in raw_segs.iter().enumerate() {
        let ts = &mut splits[i];
        ts.sort_by(|x, y| x.total_cmp(y));
        let mut dedup = Vec::with_capacity(ts.len());
        for &t in ts.iter() {
            if dedup
                .last()
                .is_none_or(|&prev: &f64| (t - prev).abs() > 1e-7)
            {
                dedup.push(t);
            }
        }
        for w in dedup.windows(2) {
            let q0 = (p0.0 + (p1.0 - p0.0) * w[0], p0.1 + (p1.1 - p0.1) * w[0]);
            let q1 = (p0.0 + (p1.0 - p0.0) * w[1], p0.1 + (p1.1 - p0.1) * w[1]);
            let k0 = quant2d(q0);
            let k1 = quant2d(q1);
            if k0 == k1 {
                continue;
            }
            let ekey = if k0 < k1 { (k0, k1) } else { (k1, k0) };
            unique_edges
                .entry(ekey)
                .or_insert_with(|| if k0 < k1 { (q0, q1) } else { (q1, q0) });
        }
    }

    // Classify left/right side of each sub-segment under boolean operation
    let eval_point = |pt: Pt64| -> bool {
        let in_a = point_in_profile_f64(pt, a);
        let in_b = point_in_profile_f64(pt, b);
        match op {
            BoolOp2D::Union => in_a || in_b,
            BoolOp2D::Subtract => in_a && !in_b,
            BoolOp2D::Intersect => in_a && in_b,
        }
    };

    let mut directed_edges: Vec<(QKey, QKey, Pt64, Pt64)> = Vec::new();
    for &(p0, p1) in unique_edges.values() {
        let dx = p1.0 - p0.0;
        let dy = p1.1 - p0.1;
        let len = dx.hypot(dy);
        if len < 1e-6 {
            continue;
        }
        let mid = ((p0.0 + p1.0) * 0.5, (p0.1 + p1.1) * 0.5);
        let nx = -dy / len; // left normal
        let ny = dx / len;
        let eps = (len * 0.1).clamp(1e-5, 2e-4);
        let left_in = eval_point((mid.0 + nx * eps, mid.1 + ny * eps));
        let right_in = eval_point((mid.0 - nx * eps, mid.1 - ny * eps));
        if left_in && !right_in {
            directed_edges.push((quant2d(p0), quant2d(p1), p0, p1));
        } else if right_in && !left_in {
            directed_edges.push((quant2d(p1), quant2d(p0), p1, p0));
        }
    }

    let loops = chain_directed_edges(&directed_edges);
    if loops.is_empty() {
        return a.clone();
    }

    // Partition into CCW outers and CW holes
    let mut outers: Vec<(f32, Vec<Vec2>)> = Vec::new();
    let mut holes: Vec<Vec<Vec2>> = Vec::new();
    for lp in loops {
        let simp = simplify_collinear(&lp);
        if simp.len() < 3 {
            continue;
        }
        let area = signed_area_2d(&simp);
        if area.abs() < 1e-4 {
            continue;
        }
        if area > 0.0 {
            outers.push((area, simp));
        } else {
            holes.push(simp);
        }
    }

    if outers.is_empty() {
        return a.clone();
    }
    outers.sort_by(|x, y| y.0.total_cmp(&x.0));
    let primary_outer = Contour2D {
        points: outers[0].1.clone(),
        kind: ContourKind::Polygon,
        name: a.outer.name.clone(),
    }
    .ensure_ccw();

    // Match extracted CW holes against preserved analytic contours so analytic cylinders survive booleans!
    let mut final_holes: Vec<Contour2D> = Vec::new();
    for h_pts in holes {
        let mut replaced = false;
        let h_area = signed_area_2d(&h_pts).abs();
        let h_cent = loop_centroid(&h_pts);
        for ah in &preserved_analytic_holes {
            let ah_area = ah.signed_area().abs();
            let ah_cent = loop_centroid(&ah.points);
            if (h_area - ah_area).abs() / ah_area.max(1e-3) < 0.05 && h_cent.dist(ah_cent) < 0.1 {
                final_holes.push(ah.clone().ensure_cw());
                replaced = true;
                break;
            }
        }
        if !replaced && primary_outer.contains_point(h_pts[0]) {
            final_holes.push(
                Contour2D {
                    points: h_pts,
                    kind: ContourKind::Polygon,
                    name: None,
                }
                .ensure_cw(),
            );
        }
    }

    Profile2D {
        outer: primary_outer,
        holes: final_holes,
    }
}

fn chain_directed_edges(edges: &[(QKey, QKey, Pt64, Pt64)]) -> Vec<Vec<Vec2>> {
    let mut adj: BTreeMap<QKey, Vec<usize>> = BTreeMap::new();
    for (idx, &(u, _, _, _)) in edges.iter().enumerate() {
        adj.entry(u).or_default().push(idx);
    }

    let mut used = vec![false; edges.len()];
    let mut loops = Vec::new();

    for start_idx in 0..edges.len() {
        if used[start_idx] {
            continue;
        }
        used[start_idx] = true;
        let (start_key, mut cur_key, p0, mut cur_pt) = edges[start_idx];
        let mut prev_dir = (cur_pt.0 - p0.0, cur_pt.1 - p0.1);
        let mut pts = vec![Vec2::new(p0.0 as f32, p0.1 as f32)];

        let mut guard = 0usize;
        while cur_key != start_key && guard <= edges.len() {
            guard += 1;
            pts.push(Vec2::new(cur_pt.0 as f32, cur_pt.1 as f32));
            let Some(cands) = adj.get(&cur_key) else {
                break;
            };
            // Pick unused outgoing edge with sharpest right turn (keeps minimal simple loops)
            let prev_ang = prev_dir.1.atan2(prev_dir.0);
            let mut best_e = None;
            let mut best_turn = f64::INFINITY;
            for &ei in cands {
                if used[ei] {
                    continue;
                }
                let (_, _, ep0, ep1) = edges[ei];
                let d = (ep1.0 - ep0.0, ep1.1 - ep0.1);
                let ang = d.1.atan2(d.0);
                // Turn angle in (0, 2*PI] measured clockwise from backward vector
                let mut turn = prev_ang - ang;
                while turn <= -std::f64::consts::PI {
                    turn += std::f64::consts::TAU;
                }
                while turn > std::f64::consts::PI {
                    turn -= std::f64::consts::TAU;
                }
                if turn < best_turn {
                    best_turn = turn;
                    best_e = Some(ei);
                }
            }
            let Some(next_i) = best_e else {
                break;
            };
            used[next_i] = true;
            let (_, next_key, np0, np1) = edges[next_i];
            prev_dir = (np1.0 - np0.0, np1.1 - np0.1);
            cur_key = next_key;
            cur_pt = np1;
        }

        if cur_key == start_key && pts.len() >= 3 {
            loops.push(pts);
        }
    }

    loops
}

fn segment_split_params(a0: Pt64, a1: Pt64, b0: Pt64, b1: Pt64) -> (Vec<f64>, Vec<f64>) {
    let da = (a1.0 - a0.0, a1.1 - a0.1);
    let db = (b1.0 - b0.0, b1.1 - b0.1);
    let denom = da.0 * db.1 - da.1 * db.0;
    let mut ta_out = Vec::new();
    let mut tb_out = Vec::new();

    if denom.abs() > 1e-10 {
        let diff = (b0.0 - a0.0, b0.1 - a0.1);
        let ta = (diff.0 * db.1 - diff.1 * db.0) / denom;
        let tb = (diff.0 * da.1 - diff.1 * da.0) / denom;
        if (-1e-7..=1.0 + 1e-7).contains(&ta) && (-1e-7..=1.0 + 1e-7).contains(&tb) {
            ta_out.push(ta.clamp(0.0, 1.0));
            tb_out.push(tb.clamp(0.0, 1.0));
        }
    } else {
        // Collinear check: project endpoints onto opposite segments
        let len_a2 = da.0 * da.0 + da.1 * da.1;
        let len_b2 = db.0 * db.0 + db.1 * db.1;
        if len_a2 > 1e-12 && len_b2 > 1e-12 {
            let dist_b0 = ((b0.0 - a0.0) * da.1 - (b0.1 - a0.1) * da.0).abs() / len_a2.sqrt();
            if dist_b0 < 1e-6 {
                for &p in &[b0, b1] {
                    let t = ((p.0 - a0.0) * da.0 + (p.1 - a0.1) * da.1) / len_a2;
                    if (-1e-7..=1.0 + 1e-7).contains(&t) {
                        ta_out.push(t.clamp(0.0, 1.0));
                    }
                }
                for &p in &[a0, a1] {
                    let t = ((p.0 - b0.0) * db.0 + (p.1 - b0.1) * db.1) / len_b2;
                    if (-1e-7..=1.0 + 1e-7).contains(&t) {
                        tb_out.push(t.clamp(0.0, 1.0));
                    }
                }
            }
        }
    }

    (ta_out, tb_out)
}

// ============================================================================
// Geometry Helpers
// ============================================================================

pub fn signed_area_2d(pts: &[Vec2]) -> f32 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0f64;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        sum += (a.x as f64) * (b.y as f64) - (b.x as f64) * (a.y as f64);
    }
    (0.5 * sum) as f32
}

fn signed_area_indices(verts: &[Vec2], idx: &[usize]) -> f64 {
    let n = idx.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0f64;
    for i in 0..n {
        let a = verts[idx[i]];
        let b = verts[idx[(i + 1) % n]];
        sum += (a.x as f64) * (b.y as f64) - (b.x as f64) * (a.y as f64);
    }
    0.5 * sum
}

fn loop_centroid(pts: &[Vec2]) -> Vec2 {
    if pts.is_empty() {
        return Vec2::ZERO;
    }
    let mut sx = 0.0f64;
    let mut sy = 0.0f64;
    for &p in pts {
        sx += p.x as f64;
        sy += p.y as f64;
    }
    let inv = 1.0 / pts.len() as f64;
    Vec2::new((sx * inv) as f32, (sy * inv) as f32)
}

#[inline]
fn cross2_f64(a: Pt64, b: Pt64, c: Pt64) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

#[inline]
fn point_in_tri_ccw_f64(p: Pt64, a: Pt64, b: Pt64, c: Pt64) -> bool {
    cross2_f64(a, b, p) >= -1e-9 && cross2_f64(b, c, p) >= -1e-9 && cross2_f64(c, a, p) >= -1e-9
}

#[inline]
fn point_in_tri_unordered_f64(p: Pt64, a: Pt64, b: Pt64, c: Pt64) -> bool {
    let c1 = cross2_f64(a, b, p);
    let c2 = cross2_f64(b, c, p);
    let c3 = cross2_f64(c, a, p);
    let has_neg = c1 < -1e-9 || c2 < -1e-9 || c3 < -1e-9;
    let has_pos = c1 > 1e-9 || c2 > 1e-9 || c3 > 1e-9;
    !(has_neg && has_pos)
}

fn point_in_loop_f64(p: Pt64, pts: &[Vec2]) -> bool {
    let n = pts.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let xi = pts[i].x as f64;
        let yi = pts[i].y as f64;
        let xj = pts[j].x as f64;
        let yj = pts[j].y as f64;
        let crosses = (yi > p.1) != (yj > p.1);
        if crosses {
            let x_int = xj + (p.1 - yj) * (xi - xj) / (yi - yj);
            if p.0 < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn point_in_profile_f64(p: Pt64, prof: &Profile2D) -> bool {
    if !point_in_loop_f64(p, &prof.outer.points) {
        return false;
    }
    for h in &prof.holes {
        if point_in_loop_f64(p, &h.points) {
            return false;
        }
    }
    true
}

fn contours_intersect(a: &[Vec2], b: &[Vec2]) -> bool {
    let na = a.len();
    let nb = b.len();
    for i in 0..na {
        let a0 = (a[i].x as f64, a[i].y as f64);
        let a1 = (a[(i + 1) % na].x as f64, a[(i + 1) % na].y as f64);
        for j in 0..nb {
            let b0 = (b[j].x as f64, b[j].y as f64);
            let b1 = (b[(j + 1) % nb].x as f64, b[(j + 1) % nb].y as f64);
            let (ta, tb) = segment_split_params(a0, a1, b0, b1);
            if !ta.is_empty() && !tb.is_empty() {
                return true;
            }
        }
    }
    false
}

fn contour_strictly_inside(inner: &Contour2D, outer: &Contour2D) -> bool {
    if inner.points.is_empty() || outer.points.is_empty() {
        return false;
    }
    if contours_intersect(&inner.points, &outer.points) {
        return false;
    }
    inner.points.iter().all(|&p| outer.contains_point(p))
}

fn contours_strictly_disjoint(a: &Contour2D, b: &Contour2D) -> bool {
    if contours_intersect(&a.points, &b.points) {
        return false;
    }
    !a.contains_point(b.points[0]) && !b.contains_point(a.points[0])
}

fn clean_loop(pts: &[Vec2]) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last().is_none_or(|&prev: &Vec2| prev.dist(p) > 1e-5) {
            out.push(p);
        }
    }
    if out.len() >= 2 && out.first().unwrap().dist(*out.last().unwrap()) <= 1e-5 {
        out.pop();
    }
    out
}

fn simplify_collinear(pts: &[Vec2]) -> Vec<Vec2> {
    let clean = clean_loop(pts);
    let n = clean.len();
    if n <= 3 {
        return clean;
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = clean[(i + n - 1) % n];
        let curr = clean[i];
        let next = clean[(i + 1) % n];
        let d1 = curr.sub(prev);
        let d2 = next.sub(curr);
        let l1 = d1.len();
        let l2 = d2.len();
        if l1 < 1e-6 || l2 < 1e-6 {
            continue;
        }
        let cross = (d1.cross(d2) / (l1 * l2)).abs();
        let dot = d1.dot(d2) / (l1 * l2);
        if cross < 1e-4 && dot > 0.0 {
            continue;
        }
        out.push(curr);
    }
    if out.len() >= 3 { out } else { clean }
}

fn detect_axis_aligned_rect(c: &Contour2D) -> Option<(Vec2, f32, f32)> {
    if !matches!(c.kind, ContourKind::Polygon) || c.points.len() != 4 {
        return None;
    }
    let (mn, mx) = c.bounds();
    let w = mx.x - mn.x;
    let h = mx.y - mn.y;
    if w < 1e-3 || h < 1e-3 {
        return None;
    }
    for &p in &c.points {
        let on_x = (p.x - mn.x).abs() < 1e-4 || (p.x - mx.x).abs() < 1e-4;
        let on_y = (p.y - mn.y).abs() < 1e-4 || (p.y - mx.y).abs() < 1e-4;
        if !(on_x && on_y) {
            return None;
        }
    }
    Some((Vec2::new((mn.x + mx.x) * 0.5, (mn.y + mx.y) * 0.5), w, h))
}

fn sample_rounded_rect(
    center: Vec2,
    w: f32,
    h: f32,
    r: f32,
    angle_rad: f32,
    arc_segs: usize,
) -> Vec<Vec2> {
    let hx = w * 0.5 - r;
    let hy = h * 0.5 - r;
    let corners = [
        (Vec2::new(hx, -hy), -FRAC_PI_2, 0.0),
        (Vec2::new(hx, hy), 0.0, FRAC_PI_2),
        (Vec2::new(-hx, hy), FRAC_PI_2, PI),
        (Vec2::new(-hx, -hy), PI, PI + FRAC_PI_2),
    ];
    let mut pts = Vec::with_capacity(4 * (arc_segs + 1));
    for (cc, a0, a1) in corners {
        for i in 0..=arc_segs {
            let t = i as f32 / arc_segs as f32;
            let a = a0 + (a1 - a0) * t;
            let local = Vec2::new(cc.x + r * a.cos(), cc.y + r * a.sin());
            pts.push(local.rotate(angle_rad).add(center));
        }
    }
    clean_loop(&pts)
}

fn sample_slot(center: Vec2, len: f32, w: f32, angle_rad: f32, semi_segs: usize) -> Vec<Vec2> {
    let r = w * 0.5;
    let hx = ((len - w) * 0.5).max(0.0);
    let mut pts = Vec::with_capacity(2 * (semi_segs + 1));
    for i in 0..=semi_segs {
        let a = -FRAC_PI_2 + PI * (i as f32 / semi_segs as f32);
        let local = Vec2::new(hx + r * a.cos(), r * a.sin());
        pts.push(local.rotate(angle_rad).add(center));
    }
    for i in 0..=semi_segs {
        let a = FRAC_PI_2 + PI * (i as f32 / semi_segs as f32);
        let local = Vec2::new(-hx + r * a.cos(), r * a.sin());
        pts.push(local.rotate(angle_rad).add(center));
    }
    clean_loop(&pts)
}

fn offset_polygon_ccw(pts: &[Vec2], delta: f32) -> Vec<Vec2> {
    let n = pts.len();
    if n < 3 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = pts[(i + n - 1) % n];
        let curr = pts[i];
        let next = pts[(i + 1) % n];
        let e0 = curr.sub(prev).normalize();
        let e1 = next.sub(curr).normalize();
        // Outward normal for CCW polygon is (ey, -ex)
        let n0 = Vec2::new(e0.y, -e0.x);
        let n1 = Vec2::new(e1.y, -e1.x);
        let bis = n0.add(n1);
        let blen = bis.len();
        if blen < 1e-5 {
            out.push(curr.add(n0.scale(delta)));
        } else {
            let bdir = bis.scale(1.0 / blen);
            let cos_half = bdir.dot(n0).max(0.25);
            out.push(curr.add(bdir.scale(delta / cos_half)));
        }
    }
    out
}

fn chamfer_polygon_corners(pts: &[Vec2], d: f32) -> Vec<Vec2> {
    let n = pts.len();
    if n < 3 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(n * 2);
    for i in 0..n {
        let prev = pts[(i + n - 1) % n];
        let curr = pts[i];
        let next = pts[(i + 1) % n];
        let v_prev = prev.sub(curr);
        let v_next = next.sub(curr);
        let lp = v_prev.len();
        let ln = v_next.len();
        let step = d.min(lp * 0.4).min(ln * 0.4);
        if step > 1e-4 {
            out.push(curr.add(v_prev.scale(step / lp)));
            out.push(curr.add(v_next.scale(step / ln)));
        } else {
            out.push(curr);
        }
    }
    clean_loop(&out)
}

fn round_polygon_corners(pts: &[Vec2], r: f32, segs: usize) -> Vec<Vec2> {
    let n = pts.len();
    if n < 3 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(n * (segs + 1));
    for i in 0..n {
        let prev = pts[(i + n - 1) % n];
        let curr = pts[i];
        let next = pts[(i + 1) % n];
        let u0 = prev.sub(curr);
        let u1 = next.sub(curr);
        let l0 = u0.len();
        let l1 = u1.len();
        if l0 < 1e-4 || l1 < 1e-4 {
            out.push(curr);
            continue;
        }
        let d0 = u0.scale(1.0 / l0);
        let d1 = u1.scale(1.0 / l1);
        let dot = d0.dot(d1).clamp(-0.999, 0.999);
        let half_ang = (dot.acos()) * 0.5;
        let tan_h = half_ang.tan();
        if tan_h < 1e-3 {
            out.push(curr);
            continue;
        }
        let max_t = (l0 * 0.42).min(l1 * 0.42);
        let t = (r / tan_h).min(max_t);
        let eff_r = t * tan_h;
        if eff_r < 1e-4 {
            out.push(curr);
            continue;
        }
        let p_start = curr.add(d0.scale(t));
        let p_end = curr.add(d1.scale(t));
        let bis = d0.add(d1).normalize();
        let center_dist = eff_r / half_ang.sin().max(1e-4);
        let center = curr.add(bis.scale(center_dist));
        let a0 = (p_start.y - center.y).atan2(p_start.x - center.x);
        let a1 = (p_end.y - center.y).atan2(p_end.x - center.x);
        let mut da = a1 - a0;
        while da > PI {
            da -= TAU;
        }
        while da < -PI {
            da += TAU;
        }
        for s in 0..=segs {
            let a = a0 + da * (s as f32 / segs as f32);
            out.push(Vec2::new(
                center.x + eff_r * a.cos(),
                center.y + eff_r * a.sin(),
            ));
        }
    }
    clean_loop(&out)
}
