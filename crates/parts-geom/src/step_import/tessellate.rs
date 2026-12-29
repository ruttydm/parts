//! Build the geometry context, dispatch surfaces and triangulate planar faces.

use crate::SurfaceKind;
use crate::nurbs::{Vec3d, ortho_basis_d};
use crate::profile2d::{Vec2, signed_area_2d, triangulate_polygon_with_holes};
use crate::step_import::assembly::eval_axis2_placement;
use crate::step_import::lexer::{StepEntity, StepVal};
use crate::step_import::units::UnitScales;
use std::collections::HashMap;

mod conics;
mod curves;
mod nurbs;
mod spherical;
mod stitch;

pub(super) struct TessTri {
    pub(super) pts: [Vec3d; 3],
    pub(super) norms: [Vec3d; 3],
}

pub(super) struct TessFace {
    pub(super) raw_name: Option<String>,
    pub(super) kind: SurfaceKind,
    pub(super) color: [f32; 3],
    pub(super) tris: Vec<TessTri>,
    /// True if `tris` carry exact analytical/NURBS vertex normals (skip faceted angle smoothing).
    pub(super) exact_normals: bool,
    /// Hint from STEP `CYLINDRICAL_SURFACE` whether this face is inward (bore).
    pub(super) cyl_inward_hint: Option<bool>,
    /// Cylinder axis origin in local mm (for split-cylinder merging).
    pub(super) cyl_origin_local: Option<Vec3d>,
}

pub(super) struct GeometryContext<'a> {
    entities: &'a HashMap<usize, StepEntity>,
    raw_points: &'a HashMap<usize, Vec3d>,
    units: UnitScales,
    vertex_pt: HashMap<usize, Vec3d>,
    axes: HashMap<usize, (Vec3d, Vec3d, Vec3d)>,
    ec_segs: HashMap<usize, usize>,
}

impl<'a> GeometryContext<'a> {
    pub(super) fn new(
        entities: &'a HashMap<usize, StepEntity>,
        raw_points: &'a HashMap<usize, Vec3d>,
        raw_dirs: &'a HashMap<usize, Vec3d>,
        units: UnitScales,
    ) -> Self {
        let mut vertex_pt = HashMap::new();
        let mut axes = HashMap::new();

        for (&id, ent) in entities {
            if let Some(args) = ent.sub_args("VERTEX_POINT")
                && let Some(pid) = args.get(1).and_then(StepVal::as_ref)
                && let Some(&p) = raw_points.get(&pid)
            {
                vertex_pt.insert(id, p.scale(units.length_to_mm));
            } else if ent.has_sub("AXIS2_PLACEMENT_3D")
                && let Some(ax) =
                    eval_axis2_placement(id, entities, raw_points, raw_dirs, units.length_to_mm)
            {
                axes.insert(id, ax);
            }
        }

        let mut ctx = Self {
            entities,
            raw_points,
            units,
            vertex_pt,
            axes,
            ec_segs: HashMap::new(),
        };
        ctx.precompute_curved_edge_segments();
        ctx
    }

    pub(super) fn tessellate_face(
        &self,
        fid: usize,
        flip_shell_sense: bool,
        fallback_color: [f32; 3],
        entity_colors: &HashMap<usize, [f32; 3]>,
    ) -> Option<TessFace> {
        let fent = self.entities.get(&fid)?;
        let fargs = fent
            .sub_args("ADVANCED_FACE")
            .or_else(|| fent.sub_args("FACE_SURFACE"))?;
        if fargs.len() < 3 {
            return None;
        }
        let raw_name = fargs
            .first()
            .and_then(StepVal::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(String::from);
        let raw_same_sense = fargs.get(3).and_then(StepVal::as_bool).unwrap_or(true);
        let same_sense = if flip_shell_sense {
            !raw_same_sense
        } else {
            raw_same_sense
        };
        let surf_id = fargs[2].as_ref()?;
        let surf = self.entities.get(&surf_id)?;
        let color = entity_colors.get(&fid).copied().unwrap_or(fallback_color);

        let mut bound_ids = Vec::new();
        fargs[1].collect_refs(&mut bound_ids);

        // Parse bounds: (is_outer, loop_id, bound_orientation)
        let mut bounds: Vec<(bool, usize, bool)> = Vec::new();
        for bid in bound_ids {
            let Some(bent) = self.entities.get(&bid) else {
                continue;
            };
            if let Some(bargs) = bent.sub_args("FACE_OUTER_BOUND") {
                if let Some(lid) = bargs.get(1).and_then(StepVal::as_ref) {
                    let orient = bargs.get(2).and_then(StepVal::as_bool).unwrap_or(true);
                    bounds.push((true, lid, orient));
                }
            } else if let Some(bargs) = bent.sub_args("FACE_BOUND")
                && let Some(lid) = bargs.get(1).and_then(StepVal::as_ref)
            {
                let orient = bargs.get(2).and_then(StepVal::as_bool).unwrap_or(true);
                bounds.push((false, lid, orient));
            }
        }

        let scale = self.units.length_to_mm;
        let ang_scale = self.units.angle_to_rad;

        // 1. CYLINDRICAL_SURFACE
        if let Some(sargs) = surf.sub_args("CYLINDRICAL_SURFACE")
            && let (Some(ax_id), Some(raw_r)) = (
                sargs.get(1).and_then(StepVal::as_ref),
                sargs.get(2).and_then(StepVal::as_f64),
            )
            && let Some(&(c_orig, c_ax, c_x)) = self.axes.get(&ax_id)
        {
            let radius = raw_r * scale;
            let tris = self.tessellate_cylinder(c_orig, c_ax, c_x, radius, same_sense, &bounds);
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Cylinder {
                    radius: radius as f32,
                    axis: c_ax.to_vec3().normalize(),
                },
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: Some(!same_sense),
                cyl_origin_local: Some(c_orig),
            });
        }

        // 2. CONICAL_SURFACE
        if let Some(sargs) = surf.sub_args("CONICAL_SURFACE")
            && let (Some(ax_id), Some(raw_r), Some(raw_semi)) = (
                sargs.get(1).and_then(StepVal::as_ref),
                sargs.get(2).and_then(StepVal::as_f64),
                sargs.get(3).and_then(StepVal::as_f64),
            )
            && let Some(&(c_orig, c_ax, c_x)) = self.axes.get(&ax_id)
        {
            let r_ref = raw_r * scale;
            let semi = raw_semi * ang_scale;
            let tris = self.tessellate_cone(c_orig, c_ax, c_x, r_ref, semi, same_sense, &bounds);
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Cone,
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            });
        }

        // 3. SPHERICAL_SURFACE
        if let Some(sargs) = surf.sub_args("SPHERICAL_SURFACE")
            && let (Some(ax_id), Some(raw_r)) = (
                sargs.get(1).and_then(StepVal::as_ref),
                sargs.get(2).and_then(StepVal::as_f64),
            )
            && let Some(&(center, z_ax, x_ax)) = self.axes.get(&ax_id)
        {
            let radius = raw_r * scale;
            let tris = self.tessellate_sphere(center, z_ax, x_ax, radius, same_sense, &bounds);
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Sphere {
                    radius: radius as f32,
                },
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            });
        }

        // 4. TOROIDAL_SURFACE
        if let Some(sargs) = surf.sub_args("TOROIDAL_SURFACE")
            && let (Some(ax_id), Some(raw_maj), Some(raw_min)) = (
                sargs.get(1).and_then(StepVal::as_ref),
                sargs.get(2).and_then(StepVal::as_f64),
                sargs.get(3).and_then(StepVal::as_f64),
            )
            && let Some(&(center, t_ax, t_x)) = self.axes.get(&ax_id)
        {
            let major_r = raw_maj * scale;
            let minor_r = raw_min * scale;
            let tris =
                self.tessellate_torus(center, t_ax, t_x, major_r, minor_r, same_sense, &bounds);
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Torus {
                    major_radius: major_r as f32,
                    minor_radius: minor_r as f32,
                    axis: t_ax.to_vec3().normalize(),
                },
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            });
        }

        // 5. B_SPLINE_SURFACE / RATIONAL_B_SPLINE_SURFACE (Trimmed NURBS!)
        if let Some(nurbs_surf) = self.parse_nurbs_surface(surf) {
            let tris = self.tessellate_nurbs(&nurbs_surf, same_sense, &bounds);
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Freeform,
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            });
        }

        // 6. PLANE (and generic planar fallback)
        let plane_frame = surf
            .sub_args("PLANE")
            .and_then(|pargs| pargs.get(1).and_then(StepVal::as_ref))
            .and_then(|aid| self.axes.get(&aid).copied());
        let tris = self.tessellate_plane(plane_frame, same_sense, &bounds);
        Some(TessFace {
            raw_name,
            kind: SurfaceKind::Plane,
            color,
            tris,
            exact_normals: false,
            cyl_inward_hint: None,
            cyl_origin_local: None,
        })
    }

    fn tessellate_plane(
        &self,
        plane_frame: Option<(Vec3d, Vec3d, Vec3d)>,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let mut tagged_loops: Vec<(bool, Vec<Vec3d>)> = Vec::new();
        for &(is_outer, lid, orient) in bounds {
            let (pts, _) = self.resolve_loop(lid, orient);
            if pts.len() >= 3 {
                tagged_loops.push((is_outer, pts));
            }
        }
        if tagged_loops.is_empty() {
            return Vec::new();
        }

        let (origin, n_exp, u_ax) = if let Some((o, z, x)) = plane_frame {
            let n = if same_sense { z } else { z.scale(-1.0) }.normalize();
            (o, n, x.normalize())
        } else {
            let pts0 = &tagged_loops[0].1;
            let n = pts0[1].sub(pts0[0]).cross(pts0[2].sub(pts0[0])).normalize();
            let (u, _) = ortho_basis_d(n);
            (pts0[0], n, u)
        };

        let u_orth = u_ax.sub(n_exp.scale(u_ax.dot(n_exp)));
        let u = if u_orth.len_sq() > 1e-12 {
            u_orth.normalize()
        } else {
            ortho_basis_d(n_exp).0
        };
        let v = n_exp.cross(u).normalize();

        let to_2d = |p: Vec3d| -> Vec2 {
            let d = p.sub(origin);
            Vec2::new(d.dot(u) as f32, d.dot(v) as f32)
        };

        // Choose outer loop: explicit FACE_OUTER_BOUND if present, else loop with largest |area|!
        let outer_idx = tagged_loops
            .iter()
            .position(|(is_outer, _)| *is_outer)
            .unwrap_or_else(|| {
                tagged_loops
                    .iter()
                    .enumerate()
                    .max_by(|(_, (_, a)), (_, (_, b))| {
                        let pa: Vec<Vec2> = a.iter().map(|&p| to_2d(p)).collect();
                        let pb: Vec<Vec2> = b.iter().map(|&p| to_2d(p)).collect();
                        signed_area_2d(&pa)
                            .abs()
                            .total_cmp(&signed_area_2d(&pb).abs())
                    })
                    .map(|(i, _)| i)
                    .unwrap_or(0)
            });

        let mut outer_pts = Vec::new();
        let mut holes_pts = Vec::new();
        for (i, (_, pts)) in tagged_loops.into_iter().enumerate() {
            if i == outer_idx {
                outer_pts = pts;
            } else {
                holes_pts.push(pts);
            }
        }

        let q2 = |q: Vec2| -> (i64, i64) {
            (
                (q.x as f64 * 100_000.0).round() as i64,
                (q.y as f64 * 100_000.0).round() as i64,
            )
        };
        let mut lookup: HashMap<(i64, i64), Vec3d> = HashMap::new();
        let outer_2d: Vec<Vec2> = outer_pts
            .iter()
            .map(|&p| {
                let q = to_2d(p);
                lookup.entry(q2(q)).or_insert(p);
                q
            })
            .collect();
        let holes_2d: Vec<Vec<Vec2>> = holes_pts
            .iter()
            .map(|h| {
                h.iter()
                    .map(|&p| {
                        let q = to_2d(p);
                        lookup.entry(q2(q)).or_insert(p);
                        q
                    })
                    .collect()
            })
            .collect();

        let tris_2d = triangulate_polygon_with_holes(&outer_2d, &holes_2d);
        let mut out = Vec::with_capacity(tris_2d.len());
        for [a, b, c] in tris_2d {
            let p0 = lookup
                .get(&q2(a))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(a.x as f64)).add(v.scale(a.y as f64)));
            let p1 = lookup
                .get(&q2(b))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(b.x as f64)).add(v.scale(b.y as f64)));
            let p2 = lookup
                .get(&q2(c))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(c.x as f64)).add(v.scale(c.y as f64)));
            if p1.sub(p0).cross(p2.sub(p0)).dot(n_exp) >= 0.0 {
                out.push(TessTri {
                    pts: [p0, p1, p2],
                    norms: [n_exp, n_exp, n_exp],
                });
            } else {
                out.push(TessTri {
                    pts: [p0, p2, p1],
                    norms: [n_exp, n_exp, n_exp],
                });
            }
        }
        out
    }
}
