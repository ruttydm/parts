//! Sample oriented edges and assemble face boundary loops.

use super::GeometryContext;
use crate::brep::adaptive_circle_segments;
use crate::nurbs::{NurbsCurve, Vec3d};
use crate::step_import::lexer::StepVal;
use std::f64::consts::TAU;

impl GeometryContext<'_> {
    fn point(&self, cp_id: usize) -> Option<Vec3d> {
        self.raw_points
            .get(&cp_id)
            .map(|p| p.scale(self.units.length_to_mm))
    }

    /// Unwrap `SURFACE_CURVE` / `SEAM_CURVE` / `TRIMMED_CURVE` to its underlying 3D curve entity ID.
    fn unwrap_curve_id(&self, mut cid: usize) -> usize {
        for _ in 0..6 {
            let Some(ent) = self.entities.get(&cid) else {
                break;
            };
            if let Some(args) = ent
                .sub_args("SURFACE_CURVE")
                .or_else(|| ent.sub_args("SEAM_CURVE"))
                .or_else(|| ent.sub_args("INTERSECTION_CURVE"))
                .or_else(|| ent.sub_args("TRIMMED_CURVE"))
                && let Some(inner) = args.get(1).and_then(StepVal::as_ref)
            {
                cid = inner;
                continue;
            }
            break;
        }
        cid
    }

    pub(super) fn precompute_curved_edge_segments(&mut self) {
        let scale = self.units.length_to_mm;

        for (&ec_id, ent) in self.entities {
            let Some(args) = ent.sub_args("EDGE_CURVE") else {
                continue;
            };
            if args.len() < 4 {
                continue;
            }
            let Some(v_start) = args[1].as_ref() else {
                continue;
            };
            let Some(v_end) = args[2].as_ref() else {
                continue;
            };
            let Some(raw_cid) = args[3].as_ref() else {
                continue;
            };
            let ec_same = args.get(4).and_then(StepVal::as_bool).unwrap_or(true);
            let cid = self.unwrap_curve_id(raw_cid);
            let Some(curve) = self.entities.get(&cid) else {
                continue;
            };

            if let Some(cargs) = curve.sub_args("CIRCLE")
                && let (Some(ax_id), Some(raw_rad)) = (
                    cargs.get(1).and_then(StepVal::as_ref),
                    cargs.get(2).and_then(StepVal::as_f64),
                )
                && let Some(&(c, z_ax, x_ax)) = self.axes.get(&ax_id)
            {
                let rad = raw_rad * scale;
                let sweep = self.circle_sweep(v_start, v_end, c, z_ax, x_ax, ec_same, rad);
                let segs = adaptive_circle_segments(rad as f32, sweep as f32, 0.05);
                self.ec_segs.insert(ec_id, segs);
            } else if let Some(eargs) = curve.sub_args("ELLIPSE")
                && let (Some(ax_id), Some(ra), Some(rb)) = (
                    eargs.get(1).and_then(StepVal::as_ref),
                    eargs.get(2).and_then(StepVal::as_f64),
                    eargs.get(3).and_then(StepVal::as_f64),
                )
                && let Some(&(c, z_ax, x_ax)) = self.axes.get(&ax_id)
            {
                let a = (ra * scale).max(1e-6);
                let b = (rb * scale).max(1e-6);
                let sweep = self.ellipse_sweep(v_start, v_end, c, z_ax, x_ax, a, b, ec_same);
                let segs = adaptive_circle_segments(a.max(b) as f32, sweep as f32, 0.05);
                self.ec_segs.insert(ec_id, segs);
            }
        }

        // Synchronize segment counts across paired curved loops on Cylinder / Cone / Torus faces
        for _ in 0..32 {
            let mut changed = false;
            for ent in self.entities.values() {
                let Some(fargs) = ent
                    .sub_args("ADVANCED_FACE")
                    .or_else(|| ent.sub_args("FACE_SURFACE"))
                else {
                    continue;
                };
                if fargs.len() < 3 {
                    continue;
                }
                let Some(surf_id) = fargs[2].as_ref() else {
                    continue;
                };
                let Some(surf) = self.entities.get(&surf_id) else {
                    continue;
                };
                if !surf.has_sub("CYLINDRICAL_SURFACE")
                    && !surf.has_sub("CONICAL_SURFACE")
                    && !surf.has_sub("TOROIDAL_SURFACE")
                {
                    continue;
                }
                let mut bound_ids = Vec::new();
                fargs[1].collect_refs(&mut bound_ids);
                let mut curved_ecs = Vec::new();
                for bid in bound_ids {
                    if let Some(bent) = self.entities.get(&bid)
                        && let Some(bargs) = bent
                            .sub_args("FACE_OUTER_BOUND")
                            .or_else(|| bent.sub_args("FACE_BOUND"))
                        && let Some(lid) = bargs.get(1).and_then(StepVal::as_ref)
                        && let Some(lent) = self.entities.get(&lid)
                        && let Some(largs) = lent.sub_args("EDGE_LOOP")
                    {
                        let mut oe_ids = Vec::new();
                        if let Some(lv) = largs.get(1) {
                            lv.collect_refs(&mut oe_ids);
                        }
                        for oe_id in oe_ids {
                            if let Some(oe) = self.entities.get(&oe_id)
                                && let Some(oeargs) = oe.sub_args("ORIENTED_EDGE")
                                && let Some(ec_id) = oeargs.get(3).and_then(StepVal::as_ref)
                                && self.ec_segs.contains_key(&ec_id)
                            {
                                curved_ecs.push(ec_id);
                            }
                        }
                    }
                }
                if curved_ecs.len() >= 2 {
                    let mx = curved_ecs
                        .iter()
                        .filter_map(|id| self.ec_segs.get(id).copied())
                        .max()
                        .unwrap_or(24);
                    for id in curved_ecs {
                        if self.ec_segs.get(&id).copied() != Some(mx) {
                            self.ec_segs.insert(id, mx);
                            changed = true;
                        }
                    }
                }
            }
            if !changed {
                break;
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn circle_sweep(
        &self,
        v_start: usize,
        v_end: usize,
        c: Vec3d,
        z_ax: Vec3d,
        x_ax: Vec3d,
        ec_same: bool,
        rad: f64,
    ) -> f64 {
        if v_start == v_end {
            return TAU;
        }
        let (Some(&p0), Some(&p1)) = (self.vertex_pt.get(&v_start), self.vertex_pt.get(&v_end))
        else {
            return TAU;
        };
        if p0.dist(p1) <= 1e-6 * rad.max(1.0) {
            return TAU;
        }
        let y_ax = z_ax.cross(x_ax).normalize();
        let d0 = p0.sub(c);
        let d1 = p1.sub(c);
        let a0 = d0.dot(y_ax).atan2(d0.dot(x_ax));
        let a1 = d1.dot(y_ax).atan2(d1.dot(x_ax));
        let mut da = if ec_same { a1 - a0 } else { a0 - a1 };
        while da <= 1e-5 {
            da += TAU;
        }
        while da > TAU + 1e-5 {
            da -= TAU;
        }
        da
    }

    #[allow(clippy::too_many_arguments)]
    fn ellipse_sweep(
        &self,
        v_start: usize,
        v_end: usize,
        c: Vec3d,
        z_ax: Vec3d,
        x_ax: Vec3d,
        a: f64,
        b: f64,
        ec_same: bool,
    ) -> f64 {
        if v_start == v_end {
            return TAU;
        }
        let (Some(&p0), Some(&p1)) = (self.vertex_pt.get(&v_start), self.vertex_pt.get(&v_end))
        else {
            return TAU;
        };
        if p0.dist(p1) <= 1e-6 * a.max(b).max(1.0) {
            return TAU;
        }
        let y_ax = z_ax.cross(x_ax).normalize();
        let d0 = p0.sub(c);
        let d1 = p1.sub(c);
        let t0 = (d0.dot(y_ax) / b).atan2(d0.dot(x_ax) / a);
        let t1 = (d1.dot(y_ax) / b).atan2(d1.dot(x_ax) / a);
        let mut dt = if ec_same { t1 - t0 } else { t0 - t1 };
        while dt <= 1e-5 {
            dt += TAU;
        }
        while dt > TAU + 1e-5 {
            dt -= TAU;
        }
        dt
    }

    /// Canonical edge curve sampling `[start ..= end]` honoring `EDGE_CURVE.same_sense` and
    /// `ORIENTED_EDGE.orientation`. Returns `(points, is_circle_or_ellipse)`.
    fn sample_edge_curve(&self, ec_id: usize, oe_same: bool) -> Option<(Vec<Vec3d>, bool)> {
        let ec = self.entities.get(&ec_id)?;
        let args = ec.sub_args("EDGE_CURVE")?;
        if args.len() < 4 {
            return None;
        }
        let v_start = args[1].as_ref()?;
        let v_end = args[2].as_ref()?;
        let raw_cid = args[3].as_ref()?;
        let ec_same = args.get(4).and_then(StepVal::as_bool).unwrap_or(true);
        let p0 = *self.vertex_pt.get(&v_start)?;
        let p1 = *self.vertex_pt.get(&v_end)?;

        let cid = self.unwrap_curve_id(raw_cid);
        let curve = self.entities.get(&cid);
        let scale = self.units.length_to_mm;

        let (mut pts, is_conic) = if let Some(c) = curve
            && let Some(cargs) = c.sub_args("CIRCLE")
            && let (Some(ax_id), Some(raw_rad)) = (
                cargs.get(1).and_then(StepVal::as_ref),
                cargs.get(2).and_then(StepVal::as_f64),
            )
            && let Some(&(center, z_ax, x_ax)) = self.axes.get(&ax_id)
        {
            let rad = raw_rad * scale;
            let y_ax = z_ax.cross(x_ax).normalize();
            let segs = self.ec_segs.get(&ec_id).copied().unwrap_or(24).max(4);
            let mut out = Vec::with_capacity(segs + 1);
            let full = v_start == v_end || p0.dist(p1) <= 1e-6 * rad.max(1.0);
            let d0 = p0.sub(center);
            let a0 = d0.dot(y_ax).atan2(d0.dot(x_ax));
            let sign = if ec_same { 1.0 } else { -1.0 };
            if full {
                out.push(p0);
                for s in 1..segs {
                    let a = a0 + sign * TAU * (s as f64 / segs as f64);
                    out.push(
                        center
                            .add(x_ax.scale(rad * a.cos()))
                            .add(y_ax.scale(rad * a.sin())),
                    );
                }
                out.push(p0);
            } else {
                let da = self.circle_sweep(v_start, v_end, center, z_ax, x_ax, ec_same, rad);
                out.push(p0);
                for s in 1..segs {
                    let a = a0 + sign * da * (s as f64 / segs as f64);
                    out.push(
                        center
                            .add(x_ax.scale(rad * a.cos()))
                            .add(y_ax.scale(rad * a.sin())),
                    );
                }
                out.push(p1);
            }
            (out, true)
        } else if let Some(c) = curve
            && let Some(eargs) = c.sub_args("ELLIPSE")
            && let (Some(ax_id), Some(ra), Some(rb)) = (
                eargs.get(1).and_then(StepVal::as_ref),
                eargs.get(2).and_then(StepVal::as_f64),
                eargs.get(3).and_then(StepVal::as_f64),
            )
            && let Some(&(center, z_ax, x_ax)) = self.axes.get(&ax_id)
        {
            let a = (ra * scale).max(1e-6);
            let b = (rb * scale).max(1e-6);
            let y_ax = z_ax.cross(x_ax).normalize();
            let segs = self.ec_segs.get(&ec_id).copied().unwrap_or(28).max(8);
            let full = v_start == v_end || p0.dist(p1) <= 1e-6 * a.max(b).max(1.0);
            let d0 = p0.sub(center);
            let t0 = (d0.dot(y_ax) / b).atan2(d0.dot(x_ax) / a);
            let sign = if ec_same { 1.0 } else { -1.0 };
            let mut out = Vec::with_capacity(segs + 1);
            if full {
                out.push(p0);
                for s in 1..segs {
                    let t = t0 + sign * TAU * (s as f64 / segs as f64);
                    out.push(
                        center
                            .add(x_ax.scale(a * t.cos()))
                            .add(y_ax.scale(b * t.sin())),
                    );
                }
                out.push(p0);
            } else {
                let dt = self.ellipse_sweep(v_start, v_end, center, z_ax, x_ax, a, b, ec_same);
                out.push(p0);
                for s in 1..segs {
                    let t = t0 + sign * dt * (s as f64 / segs as f64);
                    out.push(
                        center
                            .add(x_ax.scale(a * t.cos()))
                            .add(y_ax.scale(b * t.sin())),
                    );
                }
                out.push(p1);
            }
            (out, true)
        } else if let Some(c) = curve
            && let Some(nurbs) = self.parse_nurbs_curve(c)
        {
            let (u_min, u_max) = nurbs.domain();
            let c_start = Vec3d::from_array(nurbs.eval(u_min));
            let c_end = Vec3d::from_array(nurbs.eval(u_max));
            let tol_ep = 1e-3 * c_start.dist(c_end).max(1.0);

            let (ua, ub) = if ec_same && c_start.dist(p0) <= tol_ep && c_end.dist(p1) <= tol_ep {
                (u_min, u_max)
            } else if !ec_same && c_end.dist(p0) <= tol_ep && c_start.dist(p1) <= tol_ep {
                (u_max, u_min)
            } else {
                let u0 = closest_param_on_curve(&nurbs, p0);
                let u1 = closest_param_on_curve(&nurbs, p1);
                if (u1 - u0).abs() < 1e-9 && v_start == v_end {
                    if ec_same {
                        (u_min, u_max)
                    } else {
                        (u_max, u_min)
                    }
                } else {
                    (u0, u1)
                }
            };

            let n_segs = (nurbs.control_points.len().saturating_mul(3)).clamp(12, 48);
            let mut out = Vec::with_capacity(n_segs + 1);
            out.push(p0);
            for s in 1..n_segs {
                let t = s as f64 / n_segs as f64;
                let u = ua + (ub - ua) * t;
                out.push(Vec3d::from_array(nurbs.eval(u)));
            }
            out.push(p1);
            (out, false)
        } else if let Some(c) = curve
            && let Some(pargs) = c.sub_args("POLYLINE")
            && let Some(plist) = pargs.get(1)
        {
            let mut refs = Vec::new();
            plist.collect_refs(&mut refs);
            let mut out: Vec<Vec3d> = refs.into_iter().filter_map(|r| self.point(r)).collect();
            if out.len() >= 2 {
                if !ec_same {
                    out.reverse();
                }
                out[0] = p0;
                *out.last_mut().unwrap() = p1;
                (out, false)
            } else {
                (vec![p0, p1], false)
            }
        } else {
            (vec![p0, p1], false)
        };

        if !oe_same {
            pts.reverse();
        }
        Some((pts, is_conic))
    }

    pub(in crate::step_import) fn resolve_loop(
        &self,
        loop_id: usize,
        bound_orient: bool,
    ) -> (Vec<Vec3d>, Option<Vec3d>) {
        let Some(ent) = self.entities.get(&loop_id) else {
            return (Vec::new(), None);
        };

        // Degenerate 1-vertex pole/apex loop
        if let Some(vargs) = ent.sub_args("VERTEX_LOOP")
            && let Some(vid) = vargs.get(1).and_then(StepVal::as_ref)
            && let Some(&pt) = self.vertex_pt.get(&vid)
        {
            return (Vec::new(), Some(pt));
        }

        if let Some(pargs) = ent.sub_args("POLY_LOOP") {
            let mut refs = Vec::new();
            if let Some(lv) = pargs.get(1) {
                lv.collect_refs(&mut refs);
            }
            let mut pts: Vec<Vec3d> = refs.into_iter().filter_map(|r| self.point(r)).collect();
            if !bound_orient {
                pts.reverse();
            }
            return (pts, None);
        }

        if let Some(largs) = ent.sub_args("EDGE_LOOP") {
            let mut oe_ids = Vec::new();
            if let Some(lv) = largs.get(1) {
                lv.collect_refs(&mut oe_ids);
            }
            if !bound_orient {
                oe_ids.reverse();
            }
            let mut loop_pts = Vec::new();
            for oe_id in oe_ids {
                let Some(oe) = self.entities.get(&oe_id) else {
                    continue;
                };
                let Some(oeargs) = oe.sub_args("ORIENTED_EDGE") else {
                    continue;
                };
                let Some(ec_id) = oeargs.get(3).and_then(StepVal::as_ref) else {
                    continue;
                };
                let raw_oe_same = oeargs.get(4).and_then(StepVal::as_bool).unwrap_or(true);
                let eff_same = if bound_orient {
                    raw_oe_same
                } else {
                    !raw_oe_same
                };
                if let Some((pts, _)) = self.sample_edge_curve(ec_id, eff_same)
                    && pts.len() >= 2
                {
                    loop_pts.extend_from_slice(&pts[..pts.len() - 1]);
                }
            }
            return (loop_pts, None);
        }

        (Vec::new(), None)
    }

    pub(super) fn loop_conic_arcs(&self, loop_id: usize, bound_orient: bool) -> Vec<Vec<Vec3d>> {
        let Some(ent) = self.entities.get(&loop_id) else {
            return Vec::new();
        };
        let Some(largs) = ent.sub_args("EDGE_LOOP") else {
            return Vec::new();
        };
        let mut oe_ids = Vec::new();
        if let Some(lv) = largs.get(1) {
            lv.collect_refs(&mut oe_ids);
        }
        if !bound_orient {
            oe_ids.reverse();
        }
        let mut arcs = Vec::new();
        for oe_id in oe_ids {
            if let Some(oe) = self.entities.get(&oe_id)
                && let Some(oeargs) = oe.sub_args("ORIENTED_EDGE")
                && let Some(ec_id) = oeargs.get(3).and_then(StepVal::as_ref)
            {
                let raw_oe_same = oeargs.get(4).and_then(StepVal::as_bool).unwrap_or(true);
                let eff_same = if bound_orient {
                    raw_oe_same
                } else {
                    !raw_oe_same
                };
                if let Some((pts, true)) = self.sample_edge_curve(ec_id, eff_same) {
                    arcs.push(pts);
                }
            }
        }
        arcs
    }
}

fn closest_param_on_curve(curve: &NurbsCurve, target: Vec3d) -> f64 {
    let (u0, u1) = curve.domain();
    let samples = 40usize;
    let mut best_u = u0;
    let mut best_d2 = f64::INFINITY;
    for i in 0..=samples {
        let u = u0 + (u1 - u0) * (i as f64 / samples as f64);
        let p = Vec3d::from_array(curve.eval(u));
        let d2 = p.sub(target).len_sq();
        if d2 < best_d2 {
            best_d2 = d2;
            best_u = u;
        }
    }
    // Local golden-section refinement around best_u
    let span = (u1 - u0) / samples as f64;
    let mut lo = (best_u - span).max(u0);
    let mut hi = (best_u + span).min(u1);
    for _ in 0..16 {
        let m1 = lo + (hi - lo) * 0.381_966;
        let m2 = lo + (hi - lo) * 0.618_034;
        let d1 = Vec3d::from_array(curve.eval(m1)).sub(target).len_sq();
        let d2 = Vec3d::from_array(curve.eval(m2)).sub(target).len_sq();
        if d1 < d2 {
            hi = m2;
        } else {
            lo = m1;
        }
    }
    0.5 * (lo + hi)
}
