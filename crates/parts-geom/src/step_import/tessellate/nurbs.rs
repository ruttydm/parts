//! Decode spline control grids and knots, then tessellate trimmed NURBS faces.

use super::{GeometryContext, TessTri};
use crate::nurbs::{NurbsCurve, NurbsSurface, TrimLoop2D, TrimmedNurbsFace, Vec3d, expand_knots};
use crate::profile2d::{Vec2, signed_area_2d};
use crate::step_import::lexer::{StepEntity, StepVal};
use std::collections::HashMap;

impl GeometryContext<'_> {
    pub(super) fn parse_nurbs_curve(&self, ent: &StepEntity) -> Option<NurbsCurve> {
        let scale = self.units.length_to_mm;

        // 1. Simple B_SPLINE_CURVE_WITH_KNOTS('name', degree, (#p...), form, closed, self_int, (mults), (knots), spec)
        if let Some(args) = ent.sub_args("B_SPLINE_CURVE_WITH_KNOTS")
            && ent.kind() == Some("B_SPLINE_CURVE_WITH_KNOTS")
            && args.len() >= 8
        {
            let degree = args[1].as_usize()?;
            let mut cp_refs = Vec::new();
            args[2].collect_refs(&mut cp_refs);
            let cps: Option<Vec<[f64; 3]>> = cp_refs
                .into_iter()
                .map(|r| self.raw_points.get(&r).map(|p| p.scale(scale).to_array()))
                .collect();
            let cps = cps?;
            let mults = parse_usize_val_list(&args[6])?;
            let uniq = parse_f64_val_list(&args[7])?;
            let knots = expand_knots(&mults, &uniq);
            let weights = vec![1.0; cps.len()];
            return NurbsCurve::new(degree, knots, cps, weights).ok();
        }

        // 2. Complex B_SPLINE_CURVE + B_SPLINE_CURVE_WITH_KNOTS (+ optional RATIONAL_B_SPLINE_CURVE)
        if let Some(bsc_args) = ent.sub_args("B_SPLINE_CURVE") {
            let degree = bsc_args.first()?.as_usize()?;
            let mut cp_refs = Vec::new();
            bsc_args.get(1)?.collect_refs(&mut cp_refs);
            let cps: Option<Vec<[f64; 3]>> = cp_refs
                .into_iter()
                .map(|r| self.raw_points.get(&r).map(|p| p.scale(scale).to_array()))
                .collect();
            let cps = cps?;
            let n = cps.len();
            let knots = if let Some(kargs) = ent.sub_args("B_SPLINE_CURVE_WITH_KNOTS") {
                let mults = parse_usize_val_list(kargs.first()?)?;
                let uniq = parse_f64_val_list(kargs.get(1)?)?;
                expand_knots(&mults, &uniq)
            } else if ent.has_sub("BEZIER_CURVE") {
                bezier_knots(degree)
            } else {
                clamped_uniform_knots(n, degree)
            };
            let weights = if let Some(rargs) = ent.sub_args("RATIONAL_B_SPLINE_CURVE") {
                parse_f64_val_list(rargs.first()?)?
            } else {
                vec![1.0; n]
            };
            return NurbsCurve::new(degree, knots, cps, weights).ok();
        }

        // 3. Simple BEZIER_CURVE / QUASI_UNIFORM_CURVE / UNIFORM_CURVE
        if let Some(args) = ent
            .sub_args("BEZIER_CURVE")
            .or_else(|| ent.sub_args("QUASI_UNIFORM_CURVE"))
            .or_else(|| ent.sub_args("UNIFORM_CURVE"))
            && args.len() >= 3
        {
            let degree = args[1].as_usize()?;
            let mut cp_refs = Vec::new();
            args[2].collect_refs(&mut cp_refs);
            let cps: Option<Vec<[f64; 3]>> = cp_refs
                .into_iter()
                .map(|r| self.raw_points.get(&r).map(|p| p.scale(scale).to_array()))
                .collect();
            let cps = cps?;
            let knots = clamped_uniform_knots(cps.len(), degree);
            let weights = vec![1.0; cps.len()];
            return NurbsCurve::new(degree, knots, cps, weights).ok();
        }

        None
    }

    pub(super) fn parse_nurbs_surface(&self, ent: &StepEntity) -> Option<NurbsSurface> {
        let scale = self.units.length_to_mm;

        // 1. Simple B_SPLINE_SURFACE_WITH_KNOTS
        if let Some(args) = ent.sub_args("B_SPLINE_SURFACE_WITH_KNOTS")
            && ent.kind() == Some("B_SPLINE_SURFACE_WITH_KNOTS")
            && args.len() >= 12
        {
            let deg_u = args[1].as_usize()?;
            let deg_v = args[2].as_usize()?;
            let (nu, nv, cps) = parse_cp_grid_val(&args[3], self.raw_points, scale)?;
            let u_mults = parse_usize_val_list(&args[8])?;
            let v_mults = parse_usize_val_list(&args[9])?;
            let u_uniq = parse_f64_val_list(&args[10])?;
            let v_uniq = parse_f64_val_list(&args[11])?;
            let knots_u = expand_knots(&u_mults, &u_uniq);
            let knots_v = expand_knots(&v_mults, &v_uniq);
            return NurbsSurface::new(
                deg_u,
                deg_v,
                knots_u,
                knots_v,
                nu,
                nv,
                cps,
                vec![1.0; nu * nv],
            )
            .ok();
        }

        // 2. Complex B_SPLINE_SURFACE + B_SPLINE_SURFACE_WITH_KNOTS (+ optional RATIONAL_B_SPLINE_SURFACE)
        if let Some(bss_args) = ent.sub_args("B_SPLINE_SURFACE") {
            let deg_u = bss_args.first()?.as_usize()?;
            let deg_v = bss_args.get(1)?.as_usize()?;
            let (nu, nv, cps) = parse_cp_grid_val(bss_args.get(2)?, self.raw_points, scale)?;
            let (knots_u, knots_v) =
                if let Some(kargs) = ent.sub_args("B_SPLINE_SURFACE_WITH_KNOTS") {
                    let u_mults = parse_usize_val_list(kargs.first()?)?;
                    let v_mults = parse_usize_val_list(kargs.get(1)?)?;
                    let u_uniq = parse_f64_val_list(kargs.get(2)?)?;
                    let v_uniq = parse_f64_val_list(kargs.get(3)?)?;
                    (
                        expand_knots(&u_mults, &u_uniq),
                        expand_knots(&v_mults, &v_uniq),
                    )
                } else if ent.has_sub("BEZIER_SURFACE") {
                    (bezier_knots(deg_u), bezier_knots(deg_v))
                } else {
                    (
                        clamped_uniform_knots(nu, deg_u),
                        clamped_uniform_knots(nv, deg_v),
                    )
                };
            let weights = if let Some(rargs) = ent.sub_args("RATIONAL_B_SPLINE_SURFACE") {
                parse_weight_grid_val(rargs.first()?, nu, nv)?
            } else {
                vec![1.0; nu * nv]
            };
            return NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, cps, weights).ok();
        }

        // 3. Simple BEZIER_SURFACE / QUASI_UNIFORM_SURFACE / UNIFORM_SURFACE
        if let Some(args) = ent
            .sub_args("BEZIER_SURFACE")
            .or_else(|| ent.sub_args("QUASI_UNIFORM_SURFACE"))
            .or_else(|| ent.sub_args("UNIFORM_SURFACE"))
            && args.len() >= 4
        {
            let deg_u = args[1].as_usize()?;
            let deg_v = args[2].as_usize()?;
            let (nu, nv, cps) = parse_cp_grid_val(&args[3], self.raw_points, scale)?;
            return NurbsSurface::new(
                deg_u,
                deg_v,
                clamped_uniform_knots(nu, deg_u),
                clamped_uniform_knots(nv, deg_v),
                nu,
                nv,
                cps,
                vec![1.0; nu * nv],
            )
            .ok();
        }

        None
    }

    pub(super) fn tessellate_nurbs(
        &self,
        surf: &NurbsSurface,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let (u0, u1) = surf.domain_u();
        let (v0, v1) = surf.domain_v();
        let du = (u1 - u0).max(1e-9);
        let dv = (v1 - v0).max(1e-9);

        let project_loop = |pts_3d: &[Vec3d], is_outer: bool| -> Option<TrimLoop2D> {
            if pts_3d.len() < 3 {
                return None;
            }
            let mut uv_pts: Vec<[f64; 2]> = Vec::with_capacity(pts_3d.len());
            let mut seed: Option<[f64; 2]> = None;
            for &p in pts_3d {
                let (uv, _, _) = surf.closest_point(p.to_array(), seed);
                seed = Some(uv);
                let keep = uv_pts.last().is_none_or(|prev| {
                    ((uv[0] - prev[0]) / du).hypot((uv[1] - prev[1]) / dv) > 1e-4
                });
                if keep {
                    uv_pts.push(uv);
                }
            }
            if uv_pts.len() >= 2 {
                let f = uv_pts[0];
                let l = *uv_pts.last().unwrap();
                if ((f[0] - l[0]) / du).hypot((f[1] - l[1]) / dv) <= 1e-4 {
                    uv_pts.pop();
                }
            }
            if uv_pts.len() < 3 {
                return None;
            }
            // Verify non-degenerate UV polygon area
            let poly2: Vec<Vec2> = uv_pts
                .iter()
                .map(|&[u, v]| Vec2::new(((u - u0) / du) as f32, ((v - v0) / dv) as f32))
                .collect();
            if signed_area_2d(&poly2).abs() < 1e-5 {
                return None;
            }
            Some(TrimLoop2D::polygon(uv_pts, is_outer))
        };

        let mut outer_loop: Option<TrimLoop2D> = None;
        let mut inner_loops: Vec<TrimLoop2D> = Vec::new();
        for &(is_outer, lid, orient) in bounds {
            let (pts_3d, _) = self.resolve_loop(lid, orient);
            if is_outer && outer_loop.is_none() {
                if let Some(lp) = project_loop(&pts_3d, true) {
                    outer_loop = Some(lp);
                }
            } else if let Some(lp) = project_loop(&pts_3d, false) {
                inner_loops.push(lp);
            }
        }

        let outer = outer_loop.unwrap_or_else(|| TrimLoop2D::rect(u0, u1, v0, v1, true));
        let face = TrimmedNurbsFace {
            face_path: String::new(),
            surface: surf.clone(),
            outer_loop: outer,
            inner_loops,
            color_rgb: [0.7, 0.7, 0.7],
            is_inward: !same_sense,
        };
        let (verts, norms, tris) = face.tessellate(0.08);
        let mut out = Vec::with_capacity(tris.len());
        for [a, b, c] in tris {
            let p0 = Vec3d::from_vec3(verts[a as usize]);
            let p1 = Vec3d::from_vec3(verts[b as usize]);
            let p2 = Vec3d::from_vec3(verts[c as usize]);
            let n0 = Vec3d::from_vec3(norms[a as usize]).normalize();
            let n1 = Vec3d::from_vec3(norms[b as usize]).normalize();
            let n2 = Vec3d::from_vec3(norms[c as usize]).normalize();
            out.push(TessTri {
                pts: [p0, p1, p2],
                norms: [n0, n1, n2],
            });
        }
        out
    }
}

fn parse_usize_val_list(val: &StepVal) -> Option<Vec<usize>> {
    let list = val.as_list()?;
    list.iter().map(StepVal::as_usize).collect()
}

fn parse_f64_val_list(val: &StepVal) -> Option<Vec<f64>> {
    let list = val.as_list()?;
    list.iter().map(StepVal::as_f64).collect()
}

fn parse_cp_grid_val(
    val: &StepVal,
    raw_points: &HashMap<usize, Vec3d>,
    scale: f64,
) -> Option<(usize, usize, Vec<[f64; 3]>)> {
    let rows = val.as_list()?;
    if rows.is_empty() {
        return None;
    }
    let nu = rows.len();
    let mut nv = 0usize;
    let mut cps = Vec::new();
    for row in rows {
        let items = row.as_list()?;
        if nv == 0 {
            nv = items.len();
        } else if items.len() != nv {
            return None;
        }
        for it in items {
            let pid = it.as_ref()?;
            let pt = raw_points.get(&pid)?.scale(scale);
            cps.push(pt.to_array());
        }
    }
    if nu == 0 || nv == 0 {
        None
    } else {
        Some((nu, nv, cps))
    }
}

fn parse_weight_grid_val(val: &StepVal, nu: usize, nv: usize) -> Option<Vec<f64>> {
    let rows = val.as_list()?;
    if rows.len() != nu {
        return None;
    }
    let mut out = Vec::with_capacity(nu * nv);
    for row in rows {
        let vals = parse_f64_val_list(row)?;
        if vals.len() != nv {
            return None;
        }
        out.extend(vals);
    }
    Some(out)
}

fn bezier_knots(degree: usize) -> Vec<f64> {
    let mut k = vec![0.0; degree + 1];
    k.extend(std::iter::repeat_n(1.0, degree + 1));
    k
}

fn clamped_uniform_knots(n_ctrl: usize, degree: usize) -> Vec<f64> {
    let m = n_ctrl + degree + 1;
    let mut k = vec![0.0; m];
    let interior = n_ctrl.saturating_sub(degree + 1);
    let denom = (interior + 1) as f64;
    for i in 0..interior {
        k[degree + 1 + i] = (i + 1) as f64 / denom;
    }
    for slot in k.iter_mut().skip(n_ctrl) {
        *slot = 1.0;
    }
    k
}
