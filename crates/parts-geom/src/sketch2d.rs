//! Pure-Rust 2D parametric geometric constraint sketch solver.
//!
//! Uses damped **Levenberg–Marquardt** nonlinear least-squares optimization over 2D sketch
//! primitives (`Point2D`, `Line2D`, `Circle2D`, `Arc2D`), combined with pure-Rust **one-sided
//! Jacobi SVD** rank-revealing DOF analysis and column-pivoted QR redundant/conflict detection.
//! Solved closed loops convert directly into [`Profile2D`] for `parts_geom::ops::extrude`.

use crate::profile2d::{Contour2D, Profile2D, Vec2};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

// ============================================================================
// Sketch Entities & Constraints
// ============================================================================

/// 2D sketch point (`f64` precision for nonlinear solver stability).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Point2D {
    pub id: u32,
    pub x: f64,
    pub y: f64,
    pub construction: bool,
}

/// 2D straight line segment between two [`Point2D`] IDs.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Line2D {
    pub id: u32,
    pub start: u32,
    pub end: u32,
    pub construction: bool,
}

/// 2D full circle referencing a center [`Point2D`] ID and positive radius.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Circle2D {
    pub id: u32,
    pub center: u32,
    pub radius: f64,
    pub construction: bool,
}

/// 2D circular arc referencing `center`, `start`, and `end` [`Point2D`] IDs plus positive radius.
/// Intrinsic consistency equations `|start - center| = radius` and `|end - center| = radius`
/// are enforced automatically during solving.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Arc2D {
    pub id: u32,
    pub center: u32,
    pub start: u32,
    pub end: u32,
    pub radius: f64,
    pub ccw: bool,
    pub construction: bool,
}

/// Supported 2D geometric & dimensional sketch constraints.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum SketchConstraint {
    FixedPoint {
        point: u32,
        x: f64,
        y: f64,
    },
    Horizontal {
        p1: u32,
        p2: u32,
    },
    Vertical {
        p1: u32,
        p2: u32,
    },
    Coincident {
        p1: u32,
        p2: u32,
    },
    Distance {
        p1: u32,
        p2: u32,
        dist: f64,
    },
    PointOnLine {
        point: u32,
        line: u32,
    },
    Parallel {
        line1: u32,
        line2: u32,
    },
    Perpendicular {
        line1: u32,
        line2: u32,
    },
    EqualLength {
        line1: u32,
        line2: u32,
    },
    TangentLineCircle {
        line: u32,
        circle: u32,
    },
    Concentric {
        circle1: u32,
        circle2: u32,
    },
    Radius {
        circle: u32,
        radius: f64,
    },
    SymmetricX {
        p1: u32,
        p2: u32,
        axis_x: f64,
    },
    SymmetricY {
        p1: u32,
        p2: u32,
        axis_y: f64,
    },
    AngleDeg {
        line1: u32,
        line2: u32,
        angle_deg: f64,
    },
}

impl SketchConstraint {
    pub fn default_label(&self) -> String {
        match self {
            Self::FixedPoint { point, x, y } => format!("FixedPoint(p{point}=({x:.2},{y:.2}))"),
            Self::Horizontal { p1, p2 } => format!("Horizontal(p{p1},p{p2})"),
            Self::Vertical { p1, p2 } => format!("Vertical(p{p1},p{p2})"),
            Self::Coincident { p1, p2 } => format!("Coincident(p{p1},p{p2})"),
            Self::Distance { p1, p2, dist } => format!("Distance(p{p1},p{p2}={dist:.3})"),
            Self::PointOnLine { point, line } => format!("PointOnLine(p{point},L{line})"),
            Self::Parallel { line1, line2 } => format!("Parallel(L{line1},L{line2})"),
            Self::Perpendicular { line1, line2 } => format!("Perpendicular(L{line1},L{line2})"),
            Self::EqualLength { line1, line2 } => format!("EqualLength(L{line1},L{line2})"),
            Self::TangentLineCircle { line, circle } => {
                format!("TangentLineCircle(L{line},C{circle})")
            }
            Self::Concentric { circle1, circle2 } => format!("Concentric(C{circle1},C{circle2})"),
            Self::Radius { circle, radius } => format!("Radius(C{circle}={radius:.3})"),
            Self::SymmetricX { p1, p2, axis_x } => format!("SymmetricX(p{p1},p{p2},x={axis_x:.2})"),
            Self::SymmetricY { p1, p2, axis_y } => format!("SymmetricY(p{p1},p{p2},y={axis_y:.2})"),
            Self::AngleDeg {
                line1,
                line2,
                angle_deg,
            } => format!("AngleDeg(L{line1},L{line2}={angle_deg:.2}deg)"),
        }
    }
}

/// Constraint solver degree-of-freedom & consistency classification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum SketchStatus {
    FullyConstrained,
    UnderConstrained { free_dof: usize },
    OverConstrained { conflicting: Vec<String> },
    Unsolvable { residual: f64 },
}

/// Full diagnostic report returned by [`Sketch2D::solve`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SketchSolveReport {
    pub status: SketchStatus,
    pub iterations: usize,
    pub rms_residual: f64,
    pub max_residual: f64,
    pub variables: usize,
    pub equations: usize,
    pub jacobian_rank: usize,
    pub singular_values: Vec<f64>,
    pub diagnostic: Option<String>,
}

/// Named constraint wrapper inside [`Sketch2D`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NamedConstraint {
    pub label: String,
    pub constraint: SketchConstraint,
}

/// Parametric 2D constraint sketch container and solver.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Sketch2D {
    pub points: Vec<Point2D>,
    pub lines: Vec<Line2D>,
    pub circles: Vec<Circle2D>,
    pub arcs: Vec<Arc2D>,
    pub constraints: Vec<NamedConstraint>,
    next_id: u32,
}

impl Sketch2D {
    pub fn new() -> Self {
        Self::default()
    }

    fn alloc_id(&mut self) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    pub fn add_point(&mut self, x: f64, y: f64) -> u32 {
        let id = self.alloc_id();
        self.points.push(Point2D {
            id,
            x,
            y,
            construction: false,
        });
        id
    }

    pub fn add_construction_point(&mut self, x: f64, y: f64) -> u32 {
        let id = self.alloc_id();
        self.points.push(Point2D {
            id,
            x,
            y,
            construction: true,
        });
        id
    }

    pub fn add_line(&mut self, start: u32, end: u32) -> u32 {
        let id = self.alloc_id();
        self.lines.push(Line2D {
            id,
            start,
            end,
            construction: false,
        });
        id
    }

    pub fn add_construction_line(&mut self, start: u32, end: u32) -> u32 {
        let id = self.alloc_id();
        self.lines.push(Line2D {
            id,
            start,
            end,
            construction: true,
        });
        id
    }

    pub fn add_circle(&mut self, center: u32, radius: f64) -> u32 {
        let id = self.alloc_id();
        self.circles.push(Circle2D {
            id,
            center,
            radius: radius.max(1e-3),
            construction: false,
        });
        id
    }

    pub fn add_construction_circle(&mut self, center: u32, radius: f64) -> u32 {
        let id = self.alloc_id();
        self.circles.push(Circle2D {
            id,
            center,
            radius: radius.max(1e-3),
            construction: true,
        });
        id
    }

    pub fn add_arc(&mut self, center: u32, start: u32, end: u32, radius: f64, ccw: bool) -> u32 {
        let id = self.alloc_id();
        self.arcs.push(Arc2D {
            id,
            center,
            start,
            end,
            radius: radius.max(1e-3),
            ccw,
            construction: false,
        });
        id
    }

    pub fn add_constraint(&mut self, constraint: SketchConstraint) {
        let label = constraint.default_label();
        self.constraints.push(NamedConstraint { label, constraint });
    }

    pub fn add_named_constraint(&mut self, label: impl Into<String>, constraint: SketchConstraint) {
        self.constraints.push(NamedConstraint {
            label: label.into(),
            constraint,
        });
    }

    pub fn point(&self, id: u32) -> Option<&Point2D> {
        self.points.iter().find(|p| p.id == id)
    }

    pub fn circle(&self, id: u32) -> Option<&Circle2D> {
        self.circles.iter().find(|c| c.id == id)
    }

    pub fn arc(&self, id: u32) -> Option<&Arc2D> {
        self.arcs.iter().find(|a| a.id == id)
    }

    /// Solve all constraints with damped Levenberg–Marquardt optimization, update entity
    /// coordinates/radii in-place, and perform SVD + QR rank/conflict analysis.
    pub fn solve(&mut self) -> SketchSolveReport {
        let layout = VarLayout::build(self);
        let n = layout.num_vars;
        let mut x = layout.pack(self);

        let (mut r, owners) = eval_residuals(self, &layout, &x);
        let m = r.len();

        if n == 0 || m == 0 {
            let status = if n == 0 {
                SketchStatus::FullyConstrained
            } else {
                SketchStatus::UnderConstrained { free_dof: n }
            };
            let diagnostic = match &status {
                SketchStatus::UnderConstrained { free_dof } => {
                    Some(format!("#UNDERCONSTRAINED ({free_dof} free DOF)"))
                }
                _ => None,
            };
            return SketchSolveReport {
                status,
                iterations: 0,
                rms_residual: 0.0,
                max_residual: 0.0,
                variables: n,
                equations: m,
                jacobian_rank: 0,
                singular_values: Vec::new(),
                diagnostic,
            };
        }

        let mut cost: f64 = r.iter().map(|v| v * v).sum();
        let mut lambda = 1e-3f64;
        let mut iterations = 0usize;

        for iter in 0..200 {
            iterations = iter;
            let max_r = r.iter().fold(0.0f64, |acc, &v| acc.max(v.abs()));
            if max_r < 1e-10 {
                break;
            }

            let jac = numerical_jacobian(self, &layout, &x, m);
            // Normal equations: (J^T J + lambda * diag) dx = -J^T r
            let mut jtj = vec![0.0f64; n * n];
            let mut g = vec![0.0f64; n];
            for (row, &r_row) in r.iter().enumerate() {
                let row_off = row * n;
                for i in 0..n {
                    let ji = jac[row_off + i];
                    if ji == 0.0 {
                        continue;
                    }
                    g[i] -= ji * r_row;
                    for j in i..n {
                        jtj[i * n + j] += ji * jac[row_off + j];
                    }
                }
            }
            for i in 0..n {
                for j in 0..i {
                    jtj[i * n + j] = jtj[j * n + i];
                }
            }

            let mut accepted = false;
            for _ in 0..16 {
                let mut a_mat = jtj.clone();
                for i in 0..n {
                    let d = a_mat[i * n + i].abs().max(1e-6);
                    a_mat[i * n + i] += lambda * d;
                }
                let Some(dx) = solve_linear_system(&mut a_mat, &g, n) else {
                    lambda = (lambda * 10.0).min(1e12);
                    continue;
                };

                let step_norm = dx.iter().map(|v| v * v).sum::<f64>().sqrt();
                let mut x_cand = x.clone();
                for i in 0..n {
                    x_cand[i] += dx[i];
                }
                layout.clamp_radii(&mut x_cand);

                let (r_cand, _) = eval_residuals(self, &layout, &x_cand);
                let cost_cand: f64 = r_cand.iter().map(|v| v * v).sum();

                if cost_cand < cost {
                    x = x_cand;
                    r = r_cand;
                    cost = cost_cand;
                    lambda = (lambda * 0.3).max(1e-12);
                    accepted = true;
                    if step_norm < 1e-12 {
                        iterations = iter + 1;
                        break;
                    }
                    break;
                } else {
                    lambda = (lambda * 5.0).min(1e12);
                }
            }

            if !accepted {
                break;
            }
            let max_r_after = r.iter().fold(0.0f64, |acc, &v| acc.max(v.abs()));
            if max_r_after < 1e-10 {
                iterations = iter + 1;
                break;
            }
        }

        // Write solved parameters back into sketch entities
        layout.unpack(self, &x);

        // Final Jacobian SVD for exact rank / DOF analysis
        let final_jac = numerical_jacobian(self, &layout, &x, m);
        let singular_values = jacobi_svd_singular_values(&final_jac, m, n);
        let sigma_max = singular_values.first().copied().unwrap_or(0.0);
        let rank_tol = 1e-6 * sigma_max.max(1.0);
        let jacobian_rank = singular_values.iter().filter(|&&s| s > rank_tol).count();

        let rms_residual = (cost / m.max(1) as f64).sqrt();
        let max_residual = r.iter().fold(0.0f64, |acc, &v| acc.max(v.abs()));

        let free_dof = n.saturating_sub(jacobian_rank);
        let redundant_eqs = m.saturating_sub(jacobian_rank);

        let status = if redundant_eqs > 0 {
            let conflicting =
                identify_conflicting_constraints(&final_jac, &r, &owners, m, n, rank_tol);
            SketchStatus::OverConstrained { conflicting }
        } else if max_residual > 1e-5 {
            SketchStatus::Unsolvable {
                residual: max_residual,
            }
        } else if free_dof > 0 {
            SketchStatus::UnderConstrained { free_dof }
        } else {
            SketchStatus::FullyConstrained
        };

        let diagnostic = match &status {
            SketchStatus::FullyConstrained => None,
            SketchStatus::UnderConstrained { free_dof } => Some(format!(
                "#UNDERCONSTRAINED sketch has {free_dof} unconstrained degree(s) of freedom (rank {jacobian_rank}/{n})"
            )),
            SketchStatus::OverConstrained { conflicting } => Some(format!(
                "#OVERCONSTRAINED sketch has {redundant_eqs} redundant/conflicting equation(s): [{}]",
                conflicting.join(", ")
            )),
            SketchStatus::Unsolvable { residual } => Some(format!(
                "#UNSOLVABLE sketch failed to converge (max residual {residual:.3e})"
            )),
        };

        SketchSolveReport {
            status,
            iterations,
            rms_residual,
            max_residual,
            variables: n,
            equations: m,
            jacobian_rank,
            singular_values,
            diagnostic,
        }
    }

    /// Convert closed non-construction loops in this solved sketch into a [`Profile2D`] ready for
    /// `parts_geom::ops::extrude`.
    pub fn to_profile2d(&self, arc_segments: usize) -> Result<Profile2D, String> {
        sketch_to_profile2d(self, arc_segments)
    }
}

// ============================================================================
// Variable Packing, Constraint Residuals & Numerical Jacobian
// ============================================================================

struct VarLayout {
    point_var: HashMap<u32, usize>,
    circle_var: HashMap<u32, usize>,
    arc_var: HashMap<u32, usize>,
    line_map: HashMap<u32, (u32, u32)>,
    circle_center: HashMap<u32, u32>,
    radius_indices: Vec<usize>,
    num_vars: usize,
}

impl VarLayout {
    fn build(sk: &Sketch2D) -> Self {
        let mut point_var = HashMap::with_capacity(sk.points.len());
        let mut circle_var = HashMap::with_capacity(sk.circles.len());
        let mut arc_var = HashMap::with_capacity(sk.arcs.len());
        let mut line_map = HashMap::with_capacity(sk.lines.len());
        let mut circle_center = HashMap::with_capacity(sk.circles.len() + sk.arcs.len());
        let mut radius_indices = Vec::with_capacity(sk.circles.len() + sk.arcs.len());

        let mut idx = 0usize;
        for p in &sk.points {
            point_var.insert(p.id, idx);
            idx += 2;
        }
        for c in &sk.circles {
            circle_var.insert(c.id, idx);
            circle_center.insert(c.id, c.center);
            radius_indices.push(idx);
            idx += 1;
        }
        for a in &sk.arcs {
            arc_var.insert(a.id, idx);
            circle_center.insert(a.id, a.center);
            radius_indices.push(idx);
            idx += 1;
        }
        for l in &sk.lines {
            line_map.insert(l.id, (l.start, l.end));
        }

        Self {
            point_var,
            circle_var,
            arc_var,
            line_map,
            circle_center,
            radius_indices,
            num_vars: idx,
        }
    }

    fn pack(&self, sk: &Sketch2D) -> Vec<f64> {
        let mut x = vec![0.0f64; self.num_vars];
        for p in &sk.points {
            let i = self.point_var[&p.id];
            x[i] = p.x;
            x[i + 1] = p.y;
        }
        for c in &sk.circles {
            x[self.circle_var[&c.id]] = c.radius;
        }
        for a in &sk.arcs {
            x[self.arc_var[&a.id]] = a.radius;
        }
        x
    }

    fn unpack(&self, sk: &mut Sketch2D, x: &[f64]) {
        for p in &mut sk.points {
            let i = self.point_var[&p.id];
            p.x = x[i];
            p.y = x[i + 1];
        }
        for c in &mut sk.circles {
            c.radius = x[self.circle_var[&c.id]].max(1e-4);
        }
        for a in &mut sk.arcs {
            a.radius = x[self.arc_var[&a.id]].max(1e-4);
        }
    }

    fn clamp_radii(&self, x: &mut [f64]) {
        for &ri in &self.radius_indices {
            if x[ri] < 1e-4 {
                x[ri] = 1e-4;
            }
        }
    }

    #[inline]
    fn pt(&self, x: &[f64], id: u32) -> Option<(f64, f64)> {
        let &i = self.point_var.get(&id)?;
        Some((x[i], x[i + 1]))
    }

    #[inline]
    fn radius(&self, x: &[f64], circle_or_arc: u32) -> Option<f64> {
        if let Some(&i) = self.circle_var.get(&circle_or_arc) {
            Some(x[i])
        } else {
            self.arc_var.get(&circle_or_arc).map(|&i| x[i])
        }
    }
}

fn eval_residuals(sk: &Sketch2D, layout: &VarLayout, x: &[f64]) -> (Vec<f64>, Vec<String>) {
    let mut r = Vec::with_capacity(sk.constraints.len() * 2 + sk.arcs.len() * 2);
    let mut owners = Vec::with_capacity(sk.constraints.len() * 2 + sk.arcs.len() * 2);

    // Intrinsic Arc2D geometric consistency: start and end points lie on the arc's circle
    for arc in &sk.arcs {
        if let (Some((cx, cy)), Some((sx, sy)), Some((ex, ey)), Some(rad)) = (
            layout.pt(x, arc.center),
            layout.pt(x, arc.start),
            layout.pt(x, arc.end),
            layout.radius(x, arc.id),
        ) {
            let ds = ((sx - cx).powi(2) + (sy - cy).powi(2) + 1e-18).sqrt() - rad;
            let de = ((ex - cx).powi(2) + (ey - cy).powi(2) + 1e-18).sqrt() - rad;
            let lbl = format!("Arc{}(intrinsic)", arc.id);
            r.push(ds);
            owners.push(lbl.clone());
            r.push(de);
            owners.push(lbl);
        }
    }

    const ANGLE_SCALE: f64 = 10.0;

    for nc in &sk.constraints {
        let lbl = &nc.label;
        match nc.constraint {
            SketchConstraint::FixedPoint {
                point,
                x: tx,
                y: ty,
            } => {
                if let Some((px, py)) = layout.pt(x, point) {
                    r.push(px - tx);
                    owners.push(lbl.clone());
                    r.push(py - ty);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::Horizontal { p1, p2 } => {
                if let (Some((_, y1)), Some((_, y2))) = (layout.pt(x, p1), layout.pt(x, p2)) {
                    r.push(y2 - y1);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::Vertical { p1, p2 } => {
                if let (Some((x1, _)), Some((x2, _))) = (layout.pt(x, p1), layout.pt(x, p2)) {
                    r.push(x2 - x1);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::Coincident { p1, p2 } => {
                if let (Some((x1, y1)), Some((x2, y2))) = (layout.pt(x, p1), layout.pt(x, p2)) {
                    r.push(x2 - x1);
                    owners.push(lbl.clone());
                    r.push(y2 - y1);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::Distance { p1, p2, dist } => {
                if let (Some((x1, y1)), Some((x2, y2))) = (layout.pt(x, p1), layout.pt(x, p2)) {
                    let d = ((x2 - x1).powi(2) + (y2 - y1).powi(2) + 1e-18).sqrt();
                    r.push(d - dist);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::PointOnLine { point, line } => {
                if let (Some((px, py)), Some(&(s, e))) =
                    (layout.pt(x, point), layout.line_map.get(&line))
                    && let (Some((ax, ay)), Some((bx, by))) = (layout.pt(x, s), layout.pt(x, e))
                {
                    let dx = bx - ax;
                    let dy = by - ay;
                    let len = (dx * dx + dy * dy + 1e-18).sqrt();
                    let cross = (px - ax) * dy - (py - ay) * dx;
                    r.push(cross / len);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::Parallel { line1, line2 } => {
                if let (Some(&(s1, e1)), Some(&(s2, e2))) =
                    (layout.line_map.get(&line1), layout.line_map.get(&line2))
                    && let (Some((a1x, a1y)), Some((b1x, b1y)), Some((a2x, a2y)), Some((b2x, b2y))) = (
                        layout.pt(x, s1),
                        layout.pt(x, e1),
                        layout.pt(x, s2),
                        layout.pt(x, e2),
                    )
                {
                    let d1x = b1x - a1x;
                    let d1y = b1y - a1y;
                    let d2x = b2x - a2x;
                    let d2y = b2y - a2y;
                    let l1 = (d1x * d1x + d1y * d1y + 1e-18).sqrt();
                    let l2 = (d2x * d2x + d2y * d2y + 1e-18).sqrt();
                    let sin_t = (d1x * d2y - d1y * d2x) / (l1 * l2);
                    r.push(sin_t * ANGLE_SCALE);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::Perpendicular { line1, line2 } => {
                if let (Some(&(s1, e1)), Some(&(s2, e2))) =
                    (layout.line_map.get(&line1), layout.line_map.get(&line2))
                    && let (Some((a1x, a1y)), Some((b1x, b1y)), Some((a2x, a2y)), Some((b2x, b2y))) = (
                        layout.pt(x, s1),
                        layout.pt(x, e1),
                        layout.pt(x, s2),
                        layout.pt(x, e2),
                    )
                {
                    let d1x = b1x - a1x;
                    let d1y = b1y - a1y;
                    let d2x = b2x - a2x;
                    let d2y = b2y - a2y;
                    let l1 = (d1x * d1x + d1y * d1y + 1e-18).sqrt();
                    let l2 = (d2x * d2x + d2y * d2y + 1e-18).sqrt();
                    let cos_t = (d1x * d2x + d1y * d2y) / (l1 * l2);
                    r.push(cos_t * ANGLE_SCALE);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::EqualLength { line1, line2 } => {
                if let (Some(&(s1, e1)), Some(&(s2, e2))) =
                    (layout.line_map.get(&line1), layout.line_map.get(&line2))
                    && let (Some((a1x, a1y)), Some((b1x, b1y)), Some((a2x, a2y)), Some((b2x, b2y))) = (
                        layout.pt(x, s1),
                        layout.pt(x, e1),
                        layout.pt(x, s2),
                        layout.pt(x, e2),
                    )
                {
                    let l1 = ((b1x - a1x).powi(2) + (b1y - a1y).powi(2) + 1e-18).sqrt();
                    let l2 = ((b2x - a2x).powi(2) + (b2y - a2y).powi(2) + 1e-18).sqrt();
                    r.push(l1 - l2);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::TangentLineCircle { line, circle } => {
                if let (Some(&(s, e)), Some(&cid), Some(rad)) = (
                    layout.line_map.get(&line),
                    layout.circle_center.get(&circle),
                    layout.radius(x, circle),
                ) && let (Some((ax, ay)), Some((bx, by)), Some((cx, cy))) =
                    (layout.pt(x, s), layout.pt(x, e), layout.pt(x, cid))
                {
                    let dx = bx - ax;
                    let dy = by - ay;
                    let len = (dx * dx + dy * dy + 1e-18).sqrt();
                    let d_perp = ((cx - ax) * dy - (cy - ay) * dx) / len;
                    let dist = (d_perp * d_perp + 1e-18).sqrt();
                    r.push(dist - rad);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::Concentric { circle1, circle2 } => {
                if let (Some(&c1), Some(&c2)) = (
                    layout.circle_center.get(&circle1),
                    layout.circle_center.get(&circle2),
                ) && let (Some((x1, y1)), Some((x2, y2))) = (layout.pt(x, c1), layout.pt(x, c2))
                {
                    r.push(x2 - x1);
                    owners.push(lbl.clone());
                    r.push(y2 - y1);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::Radius { circle, radius } => {
                if let Some(rad) = layout.radius(x, circle) {
                    r.push(rad - radius);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::SymmetricX { p1, p2, axis_x } => {
                if let (Some((x1, y1)), Some((x2, y2))) = (layout.pt(x, p1), layout.pt(x, p2)) {
                    r.push(0.5 * (x1 + x2) - axis_x);
                    owners.push(lbl.clone());
                    r.push(y1 - y2);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::SymmetricY { p1, p2, axis_y } => {
                if let (Some((x1, y1)), Some((x2, y2))) = (layout.pt(x, p1), layout.pt(x, p2)) {
                    r.push(0.5 * (y1 + y2) - axis_y);
                    owners.push(lbl.clone());
                    r.push(x1 - x2);
                    owners.push(lbl.clone());
                }
            }
            SketchConstraint::AngleDeg {
                line1,
                line2,
                angle_deg,
            } => {
                if let (Some(&(s1, e1)), Some(&(s2, e2))) =
                    (layout.line_map.get(&line1), layout.line_map.get(&line2))
                    && let (Some((a1x, a1y)), Some((b1x, b1y)), Some((a2x, a2y)), Some((b2x, b2y))) = (
                        layout.pt(x, s1),
                        layout.pt(x, e1),
                        layout.pt(x, s2),
                        layout.pt(x, e2),
                    )
                {
                    let d1x = b1x - a1x;
                    let d1y = b1y - a1y;
                    let d2x = b2x - a2x;
                    let d2y = b2y - a2y;
                    let l1 = (d1x * d1x + d1y * d1y + 1e-18).sqrt();
                    let l2 = (d2x * d2x + d2y * d2y + 1e-18).sqrt();
                    let cross = (d1x * d2y - d1y * d2x) / (l1 * l2);
                    let dot = (d1x * d2x + d1y * d2y) / (l1 * l2);
                    let actual = cross.atan2(dot);
                    let target = angle_deg.to_radians();
                    let diff = (actual - target + PI).rem_euclid(TAU) - PI;
                    r.push(diff * ANGLE_SCALE);
                    owners.push(lbl.clone());
                }
            }
        }
    }

    (r, owners)
}

fn numerical_jacobian(sk: &Sketch2D, layout: &VarLayout, x: &[f64], m: usize) -> Vec<f64> {
    let n = x.len();
    let mut jac = vec![0.0f64; m * n];
    let h = 1e-7f64;
    let mut xp = x.to_vec();

    for j in 0..n {
        let orig = x[j];
        xp[j] = orig + h;
        let (rp, _) = eval_residuals(sk, layout, &xp);
        xp[j] = orig - h;
        let (rm, _) = eval_residuals(sk, layout, &xp);
        xp[j] = orig;

        let inv_2h = 0.5 / h;
        for i in 0..m {
            jac[i * n + j] = (rp[i] - rm[i]) * inv_2h;
        }
    }
    jac
}

// ============================================================================
// Pure-Rust Linear Algebra: Pivoted Gaussian Elimination, Jacobi SVD & Row-QR
// ============================================================================

fn solve_linear_system(a: &mut [f64], b: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut rhs = b.to_vec();
    for k in 0..n {
        let mut piv_row = k;
        let mut piv_val = a[k * n + k].abs();
        for i in (k + 1)..n {
            let v = a[i * n + k].abs();
            if v > piv_val {
                piv_val = v;
                piv_row = i;
            }
        }
        if piv_val < 1e-15 || !piv_val.is_finite() {
            return None;
        }
        if piv_row != k {
            for j in k..n {
                a.swap(k * n + j, piv_row * n + j);
            }
            rhs.swap(k, piv_row);
        }

        let diag = a[k * n + k];
        for i in (k + 1)..n {
            let factor = a[i * n + k] / diag;
            if factor == 0.0 {
                continue;
            }
            a[i * n + k] = 0.0;
            for j in (k + 1)..n {
                a[i * n + j] -= factor * a[k * n + j];
            }
            rhs[i] -= factor * rhs[k];
        }
    }

    let mut x = vec![0.0f64; n];
    for i in (0..n).rev() {
        let mut s = rhs[i];
        for j in (i + 1)..n {
            s -= a[i * n + j] * x[j];
        }
        let d = a[i * n + i];
        if d.abs() < 1e-15 {
            return None;
        }
        x[i] = s / d;
    }
    Some(x)
}

/// Pure-Rust one-sided Jacobi SVD returning sorted descending singular values of `m × n` matrix `a`
/// without squaring the condition number.
fn jacobi_svd_singular_values(a: &[f64], m: usize, n: usize) -> Vec<f64> {
    if m == 0 || n == 0 {
        return Vec::new();
    }
    // Work on the smaller column dimension (transpose if m < n)
    let (rows, cols, mut mat) = if m >= n {
        // Store column-major for cache-friendly Givens sweeps
        let mut cm = vec![0.0f64; m * n];
        for r in 0..m {
            for c in 0..n {
                cm[c * m + r] = a[r * n + c];
            }
        }
        (m, n, cm)
    } else {
        // Transpose: columns are rows of A
        let mut cm = vec![0.0f64; n * m];
        for r in 0..m {
            for c in 0..n {
                cm[r * n + c] = a[r * n + c];
            }
        }
        (n, m, cm)
    };

    for _sweep in 0..24 {
        let mut max_off = 0.0f64;
        for p in 0..cols {
            for q in (p + 1)..cols {
                let mut app = 0.0f64;
                let mut aqq = 0.0f64;
                let mut apq = 0.0f64;
                let p_off = p * rows;
                let q_off = q * rows;
                for i in 0..rows {
                    let vp = mat[p_off + i];
                    let vq = mat[q_off + i];
                    app += vp * vp;
                    aqq += vq * vq;
                    apq += vp * vq;
                }
                let denom = (app * aqq).sqrt();
                if denom < 1e-30 {
                    continue;
                }
                let ratio = apq.abs() / denom;
                if ratio > max_off {
                    max_off = ratio;
                }
                if ratio <= 1e-13 {
                    continue;
                }
                let tau = (aqq - app) / (2.0 * apq);
                let t = if tau >= 0.0 {
                    1.0 / (tau + (1.0 + tau * tau).sqrt())
                } else {
                    -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;
                for i in 0..rows {
                    let vp = mat[p_off + i];
                    let vq = mat[q_off + i];
                    mat[p_off + i] = c * vp - s * vq;
                    mat[q_off + i] = s * vp + c * vq;
                }
            }
        }
        if max_off <= 1e-12 {
            break;
        }
    }

    let mut sigmas = Vec::with_capacity(cols);
    for c in 0..cols {
        let off = c * rows;
        let norm = mat[off..off + rows]
            .iter()
            .map(|v| v * v)
            .sum::<f64>()
            .sqrt();
        sigmas.push(norm);
    }
    sigmas.sort_by(|a, b| b.total_cmp(a));
    sigmas
}

/// Identify conflicting or linearly dependent constraint labels using nonzero residuals plus
/// column-pivoted modified Gram–Schmidt on the rows of `J`.
fn identify_conflicting_constraints(
    jac: &[f64],
    residuals: &[f64],
    owners: &[String],
    m: usize,
    n: usize,
    tol: f64,
) -> Vec<String> {
    let mut conflicting: Vec<String> = Vec::new();
    let mut push_unique = |lbl: &str| {
        if !conflicting.iter().any(|s| s == lbl) {
            conflicting.push(lbl.to_string());
        }
    };

    // 1. Any constraint with nonzero residual at the LM minimum directly participates in the conflict
    for i in 0..m {
        if residuals[i].abs() > 1e-5 {
            push_unique(&owners[i]);
        }
    }

    // 2. Column-pivoted Gram–Schmidt over rows of J detects redundant/linearly dependent rows
    let mut rows: Vec<Vec<f64>> = (0..m).map(|i| jac[i * n..(i + 1) * n].to_vec()).collect();
    let mut perm: Vec<usize> = (0..m).collect();

    let mut basis_count = 0usize;
    for k in 0..m {
        // Pick remaining row with largest residual norm
        let mut best_idx = k;
        let mut best_norm = 0.0f64;
        for (i, row_vec) in rows.iter().enumerate().skip(k) {
            let norm = row_vec.iter().map(|v| v * v).sum::<f64>().sqrt();
            if norm > best_norm {
                best_norm = norm;
                best_idx = i;
            }
        }
        if best_norm <= tol {
            break;
        }
        rows.swap(k, best_idx);
        perm.swap(k, best_idx);
        for v in &mut rows[k] {
            *v /= best_norm;
        }
        for i in (k + 1)..m {
            let dot: f64 = rows[k].iter().zip(rows[i].iter()).map(|(a, b)| a * b).sum();
            for j in 0..n {
                rows[i][j] -= dot * rows[k][j];
            }
        }
        basis_count = k + 1;
    }

    for &orig_row in &perm[basis_count..m] {
        push_unique(&owners[orig_row]);
    }

    conflicting
}

// ============================================================================
// Solved Sketch -> Profile2D Extraction (Ready for `parts_geom::ops::extrude`)
// ============================================================================

struct CurveEdge {
    start: Vec2,
    end: Vec2,
    interior_pts: Vec<Vec2>,
}

/// Convert solved closed non-construction loops and circles in `sketch` into a [`Profile2D`]
/// (`outer` CCW contour + interior CW `holes`) directly usable with [`crate::ops::extrude`].
pub fn sketch_to_profile2d(sketch: &Sketch2D, arc_segments: usize) -> Result<Profile2D, String> {
    let pt_map: HashMap<u32, Vec2> = sketch
        .points
        .iter()
        .map(|p| (p.id, Vec2::new(p.x as f32, p.y as f32)))
        .collect();

    let mut contours: Vec<Contour2D> = Vec::new();

    // 1. Standalone non-construction Circle2D entities -> exact analytic Contour2D::circle
    for c in &sketch.circles {
        if c.construction {
            continue;
        }
        let Some(&center) = pt_map.get(&c.center) else {
            return Err(format!(
                "circle {} references missing center point {}",
                c.id, c.center
            ));
        };
        contours
            .push(Contour2D::circle(center, c.radius as f32).with_name(format!("circle_{}", c.id)));
    }

    // 2. Collect non-construction Line2D and Arc2D edges and chain into closed loops
    let mut edges: Vec<CurveEdge> = Vec::new();
    for l in &sketch.lines {
        if l.construction {
            continue;
        }
        let (Some(&a), Some(&b)) = (pt_map.get(&l.start), pt_map.get(&l.end)) else {
            return Err(format!("line {} references missing endpoint", l.id));
        };
        if a.dist(b) > 1e-4 {
            edges.push(CurveEdge {
                start: a,
                end: b,
                interior_pts: Vec::new(),
            });
        }
    }

    let segs = arc_segments.max(6);
    for a in &sketch.arcs {
        if a.construction {
            continue;
        }
        let (Some(&c), Some(&s), Some(&e)) = (
            pt_map.get(&a.center),
            pt_map.get(&a.start),
            pt_map.get(&a.end),
        ) else {
            return Err(format!("arc {} references missing point", a.id));
        };
        let ang_s = ((s.y - c.y) as f64).atan2((s.x - c.x) as f64);
        let ang_e = ((e.y - c.y) as f64).atan2((e.x - c.x) as f64);
        let mut sweep = if a.ccw {
            (ang_e - ang_s).rem_euclid(TAU)
        } else {
            -((ang_s - ang_e).rem_euclid(TAU))
        };
        if sweep.abs() < 1e-6 {
            sweep = if a.ccw { TAU } else { -TAU };
        }
        let mut interior_pts = Vec::with_capacity(segs - 1);
        for k in 1..segs {
            let t = k as f64 / segs as f64;
            let ang = ang_s + sweep * t;
            interior_pts.push(Vec2::new(
                c.x + (a.radius * ang.cos()) as f32,
                c.y + (a.radius * ang.sin()) as f32,
            ));
        }
        edges.push(CurveEdge {
            start: s,
            end: e,
            interior_pts,
        });
    }

    // Chain edges into closed loops
    let tol = 1e-2f32;
    let mut used = vec![false; edges.len()];
    for seed in 0..edges.len() {
        if used[seed] {
            continue;
        }
        used[seed] = true;
        let loop_start = edges[seed].start;
        let mut cur_end = edges[seed].end;
        let mut pts = Vec::new();
        pts.push(edges[seed].start);
        pts.extend_from_slice(&edges[seed].interior_pts);

        let mut closed = cur_end.dist(loop_start) <= tol;
        while !closed {
            let mut next_match: Option<(usize, bool, f32)> = None;
            for (i, e) in edges.iter().enumerate() {
                if used[i] {
                    continue;
                }
                let ds = cur_end.dist(e.start);
                let de = cur_end.dist(e.end);
                if ds <= tol && next_match.is_none_or(|(_, _, bd)| ds < bd) {
                    next_match = Some((i, false, ds));
                }
                if de <= tol && next_match.is_none_or(|(_, _, bd)| de < bd) {
                    next_match = Some((i, true, de));
                }
            }
            let Some((ni, rev, _)) = next_match else {
                break;
            };
            used[ni] = true;
            if rev {
                pts.push(edges[ni].end);
                for &p in edges[ni].interior_pts.iter().rev() {
                    pts.push(p);
                }
                cur_end = edges[ni].start;
            } else {
                pts.push(edges[ni].start);
                pts.extend_from_slice(&edges[ni].interior_pts);
                cur_end = edges[ni].end;
            }
            if cur_end.dist(loop_start) <= tol {
                closed = true;
            }
        }

        if closed && pts.len() >= 3 {
            contours.push(Contour2D::polygon(&pts));
        }
    }

    if contours.is_empty() {
        return Err("sketch contains no closed non-construction contour".into());
    }

    // Largest absolute-area contour is the outer boundary; interior contours are holes
    let mut best_idx = 0usize;
    let mut best_area = 0.0f32;
    for (i, c) in contours.iter().enumerate() {
        let a = c.signed_area().abs();
        if a > best_area {
            best_area = a;
            best_idx = i;
        }
    }

    let outer = contours.remove(best_idx).ensure_ccw();
    let mut holes = Vec::new();
    for c in contours {
        if let Some(&sample_pt) = c.points.first()
            && outer.contains_point(sample_pt)
        {
            holes.push(c.ensure_cw());
        }
    }

    Ok(Profile2D { outer, holes })
}
