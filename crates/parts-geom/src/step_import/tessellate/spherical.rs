//! Tessellate spherical and toroidal faces across parameter seams.

use super::stitch::{
    align_rings_d, collect_boundary_edge_keys, refine_uv_tris_interior, stitch_ring_strip,
};
use super::{GeometryContext, TessTri};
use crate::brep::adaptive_circle_segments;
use crate::nurbs::Vec3d;
use crate::profile2d::{Vec2, signed_area_2d, triangulate_polygon_with_holes};
use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

impl GeometryContext<'_> {
    pub(super) fn tessellate_sphere(
        &self,
        center: Vec3d,
        z_ax: Vec3d,
        x_ax: Vec3d,
        radius: f64,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let y_ax = z_ax.cross(x_ax).normalize();
        let sph_n = |p: Vec3d| -> Vec3d {
            let r = p.sub(center).normalize();
            if same_sense { r } else { r.scale(-1.0) }
        };

        let mut loops = Vec::new();
        for &(_, lid, orient) in bounds {
            let (pts, _) = self.resolve_loop(lid, orient);
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }

        // Case A: 1 closed circle loop (hemisphere or spherical cap — preserves exact AP214 sphere watertightness!)
        if loops.len() == 1 {
            let eq = &loops[0];
            let n_lon = eq.len();
            let mean = eq
                .iter()
                .fold(Vec3d::ZERO, |a, &p| a.add(p))
                .scale(1.0 / n_lon as f64);
            let mut sum_cross = Vec3d::ZERO;
            for i in 0..n_lon {
                let a = eq[i].sub(mean);
                let b = eq[(i + 1) % n_lon].sub(mean);
                sum_cross = sum_cross.add(a.cross(b));
            }
            let ring_is_degenerate_seam = sum_cross.len() < 1e-3 * radius * radius;

            if !ring_is_degenerate_seam {
                let pole_dir = sum_cross.normalize();
                // Compute latitude of the ring relative to pole_dir
                let z_ring = mean.sub(center).dot(pole_dir).clamp(-radius, radius);
                let phi_start = (z_ring / radius).asin();
                let pole = center.add(pole_dir.scale(radius));
                let n_lat = (n_lon / 4).clamp(4, 24);
                let mut rings: Vec<Vec<Vec3d>> = Vec::with_capacity(n_lat);
                rings.push(eq.clone());
                for lat in 1..n_lat {
                    let phi = phi_start + (FRAC_PI_2 - phi_start) * (lat as f64 / n_lat as f64);
                    let (sp, cp) = phi.sin_cos();
                    let r = rings[0]
                        .iter()
                        .map(|&ep| {
                            let d = ep.sub(center);
                            let rd = d.sub(pole_dir.scale(d.dot(pole_dir))).normalize();
                            center
                                .add(rd.scale(radius * cp))
                                .add(pole_dir.scale(radius * sp))
                        })
                        .collect();
                    rings.push(r);
                }
                let mut tris = Vec::with_capacity(n_lon * n_lat * 2);
                for lat in 0..(n_lat - 1) {
                    for i in 0..n_lon {
                        let j = (i + 1) % n_lon;
                        let (p00, p01, p11, p10) = (
                            rings[lat][i],
                            rings[lat][j],
                            rings[lat + 1][j],
                            rings[lat + 1][i],
                        );
                        let (n00, n01, n11, n10) = (sph_n(p00), sph_n(p01), sph_n(p11), sph_n(p10));
                        let exp = n00.add(n11);
                        if p01.sub(p00).cross(p11.sub(p00)).dot(exp) >= 0.0 {
                            tris.push(TessTri {
                                pts: [p00, p01, p11],
                                norms: [n00, n01, n11],
                            });
                            tris.push(TessTri {
                                pts: [p00, p11, p10],
                                norms: [n00, n11, n10],
                            });
                        } else {
                            tris.push(TessTri {
                                pts: [p00, p11, p01],
                                norms: [n00, n11, n01],
                            });
                            tris.push(TessTri {
                                pts: [p00, p10, p11],
                                norms: [n00, n10, n11],
                            });
                        }
                    }
                }
                let top_r = rings.last().unwrap();
                let npole = sph_n(pole);
                for i in 0..n_lon {
                    let j = (i + 1) % n_lon;
                    let (p0, p1) = (top_r[i], top_r[j]);
                    let (n0, n1) = (sph_n(p0), sph_n(p1));
                    if p1.sub(p0).cross(pole.sub(p0)).dot(npole) >= 0.0 {
                        tris.push(TessTri {
                            pts: [p0, p1, pole],
                            norms: [n0, n1, npole],
                        });
                    } else {
                        tris.push(TessTri {
                            pts: [p0, pole, p1],
                            norms: [n0, npole, n1],
                        });
                    }
                }
                return tris;
            }
        }

        // Case B: Two latitude circle rings (spherical zone / band)
        if loops.len() == 2 && loops[0].len() == loops[1].len() {
            let mut r0 = loops[0].clone();
            let mut r1 = loops[1].clone();
            align_rings_d(&mut r0, &mut r1, center, z_ax);
            let n_lon = r0.len();
            let n_lat = (n_lon / 4).clamp(4, 16);
            let mut rings: Vec<Vec<Vec3d>> = Vec::with_capacity(n_lat + 1);
            for k in 0..=n_lat {
                let t = k as f64 / n_lat as f64;
                if k == 0 {
                    rings.push(r0.clone());
                } else if k == n_lat {
                    rings.push(r1.clone());
                } else {
                    let ring = (0..n_lon)
                        .map(|i| {
                            let d = r0[i].sub(center).lerp(r1[i].sub(center), t).normalize();
                            center.add(d.scale(radius))
                        })
                        .collect();
                    rings.push(ring);
                }
            }
            let mut tris = Vec::with_capacity(n_lon * n_lat * 2);
            for lat in 0..n_lat {
                tris.extend(stitch_ring_strip(&rings[lat], &rings[lat + 1], &sph_n));
            }
            return tris;
        }

        // Case C: Full 360°×180° UV sphere (unbounded or meridian-seam SolidWorks/OCCT full sphere)
        let n_lon = adaptive_circle_segments(radius as f32, TAU as f32, 0.05).clamp(16, 48);
        let n_lat = (n_lon / 2).clamp(8, 24);
        let south = center.sub(z_ax.scale(radius));
        let north = center.add(z_ax.scale(radius));
        let mut rings: Vec<Vec<Vec3d>> = Vec::with_capacity(n_lat - 1);
        for lat in 1..n_lat {
            let phi = -FRAC_PI_2 + PI * (lat as f64 / n_lat as f64);
            let (sp, cp) = phi.sin_cos();
            let mut ring = Vec::with_capacity(n_lon);
            for lon in 0..n_lon {
                let th = TAU * (lon as f64 / n_lon as f64);
                let rd = x_ax.scale(th.cos()).add(y_ax.scale(th.sin()));
                ring.push(
                    center
                        .add(rd.scale(radius * cp))
                        .add(z_ax.scale(radius * sp)),
                );
            }
            rings.push(ring);
        }

        let mut tris = Vec::with_capacity(n_lon * n_lat * 2);
        // South cap
        let ns = sph_n(south);
        for i in 0..n_lon {
            let j = (i + 1) % n_lon;
            let (p0, p1) = (rings[0][i], rings[0][j]);
            let (n0, n1) = (sph_n(p0), sph_n(p1));
            if p1.sub(p0).cross(south.sub(p0)).dot(ns) >= 0.0 {
                tris.push(TessTri {
                    pts: [p0, p1, south],
                    norms: [n0, n1, ns],
                });
            } else {
                tris.push(TessTri {
                    pts: [p0, south, p1],
                    norms: [n0, ns, n1],
                });
            }
        }
        // Middle latitude bands
        for lat in 0..(rings.len() - 1) {
            tris.extend(stitch_ring_strip(&rings[lat], &rings[lat + 1], &sph_n));
        }
        // North cap
        let top = rings.last().unwrap();
        let nn = sph_n(north);
        for i in 0..n_lon {
            let j = (i + 1) % n_lon;
            let (p0, p1) = (top[i], top[j]);
            let (n0, n1) = (sph_n(p0), sph_n(p1));
            if p1.sub(p0).cross(north.sub(p0)).dot(nn) >= 0.0 {
                tris.push(TessTri {
                    pts: [p0, p1, north],
                    norms: [n0, n1, nn],
                });
            } else {
                tris.push(TessTri {
                    pts: [p0, north, p1],
                    norms: [n0, nn, n1],
                });
            }
        }
        tris
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn tessellate_torus(
        &self,
        center: Vec3d,
        t_ax: Vec3d,
        t_x: Vec3d,
        major_r: f64,
        minor_r: f64,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let t_y = t_ax.cross(t_x).normalize();
        let tor_n = |rd: Vec3d, v_ang: f64| -> Vec3d {
            let n = rd
                .scale(v_ang.cos())
                .add(t_ax.scale(v_ang.sin()))
                .normalize();
            if same_sense { n } else { n.scale(-1.0) }
        };

        let mut loops = Vec::new();
        for &(_, lid, orient) in bounds {
            let (pts, _) = self.resolve_loop(lid, orient);
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }

        // Case A: Two full circular rings (upper/lower half-torus OR toroidal fillet band v0..v1!)
        if loops.len() == 2 && loops[0].len() == loops[1].len() {
            let mut r0 = loops[0].clone();
            let mut r1 = loops[1].clone();
            let minor_angle = |p: Vec3d| -> f64 {
                let d = p.sub(center);
                let z = d.dot(t_ax);
                let rho = d.sub(t_ax.scale(z)).len();
                z.atan2(rho - major_r)
            };
            let v0 = minor_angle(r0[0]);
            let v1 = minor_angle(r1[0]);

            // Special exact path for our half-torus (outer equator v≈0 and inner equator v≈±π)
            let is_half_torus = (v0.abs() < 0.05 && (v1.abs() - PI).abs() < 0.05)
                || (v1.abs() < 0.05 && (v0.abs() - PI).abs() < 0.05);

            if is_half_torus {
                let rad0 = r0[0].sub(center).len();
                let (mut outer_r, mut inner_r) = if rad0 > major_r { (r0, r1) } else { (r1, r0) };
                let w = outer_r[0]
                    .sub(center)
                    .cross(outer_r[1].sub(center))
                    .dot(t_ax);
                let sign = if w >= 0.0 { 1.0f64 } else { -1.0f64 };
                align_rings_d(&mut outer_r, &mut inner_r, center, t_ax);
                let n_maj = outer_r.len();
                let n_min = (n_maj / 2).clamp(8, 32);
                let mut rows: Vec<Vec<(Vec3d, Vec3d)>> = Vec::with_capacity(n_min + 1);
                for k in 0..=n_min {
                    let phi = sign * PI * (k as f64 / n_min as f64);
                    let (sp, cp) = phi.sin_cos();
                    let mut row = Vec::with_capacity(n_maj);
                    for i in 0..n_maj {
                        let d = outer_r[i].sub(center);
                        let rd = d.sub(t_ax.scale(d.dot(t_ax))).normalize();
                        let nrm = tor_n(rd, phi);
                        let pos = if k == 0 {
                            outer_r[i]
                        } else if k == n_min {
                            inner_r[i]
                        } else {
                            center
                                .add(rd.scale(major_r + minor_r * cp))
                                .add(t_ax.scale(minor_r * sp))
                        };
                        row.push((pos, nrm));
                    }
                    rows.push(row);
                }
                return stitch_torus_rows(&rows, true);
            } else {
                // General 2-ring toroidal fillet band between arbitrary minor angles v0 and v1!
                align_rings_d(&mut r0, &mut r1, center, t_ax);
                let mut dv = v1 - v0;
                while dv > PI {
                    dv -= TAU;
                }
                while dv < -PI {
                    dv += TAU;
                }
                let n_maj = r0.len();
                let n_min =
                    adaptive_circle_segments(minor_r as f32, dv.abs() as f32, 0.05).clamp(4, 24);
                let mut rows: Vec<Vec<(Vec3d, Vec3d)>> = Vec::with_capacity(n_min + 1);
                for k in 0..=n_min {
                    let phi = v0 + dv * (k as f64 / n_min as f64);
                    let (sp, cp) = phi.sin_cos();
                    let mut row = Vec::with_capacity(n_maj);
                    for i in 0..n_maj {
                        let d = r0[i].sub(center);
                        let rd = d.sub(t_ax.scale(d.dot(t_ax))).normalize();
                        let nrm = tor_n(rd, phi);
                        let pos = if k == 0 {
                            r0[i]
                        } else if k == n_min {
                            r1[i]
                        } else {
                            center
                                .add(rd.scale(major_r + minor_r * cp))
                                .add(t_ax.scale(minor_r * sp))
                        };
                        row.push((pos, nrm));
                    }
                    rows.push(row);
                }
                return stitch_torus_rows(&rows, true);
            }
        }

        // Case B: Bounded toroidal fillet patch (1 outer loop, e.g. 90° corner fillet / elbow)
        if !loops.is_empty() {
            let raw_uv = |p: Vec3d| -> (f64, f64) {
                let d = p.sub(center);
                let z = d.dot(t_ax);
                let u = d.dot(t_y).atan2(d.dot(t_x));
                let rho = d.sub(t_ax.scale(z)).len();
                let v = z.atan2(rho - major_r);
                (u, v)
            };
            let from_uv = |u: f64, v: f64| -> (Vec3d, Vec3d) {
                let rd = t_x.scale(u.cos()).add(t_y.scale(u.sin()));
                let pos = center
                    .add(rd.scale(major_r + minor_r * v.cos()))
                    .add(t_ax.scale(minor_r * v.sin()));
                (pos, tor_n(rd, v))
            };
            let unwrapped = unwrap_continuous_torus_loop(&loops[0], &raw_uv);
            let outer_uv: Vec<Vec2> = unwrapped
                .iter()
                .map(|&(u, v, _)| Vec2::new(u as f32, v as f32))
                .collect();
            let area = signed_area_2d(&outer_uv).abs();
            if area > 1e-4 {
                let mut lookup = HashMap::new();
                let q2 = |q: Vec2| -> (i64, i64) {
                    (
                        (q.x as f64 * 100_000.0).round() as i64,
                        (q.y as f64 * 100_000.0).round() as i64,
                    )
                };
                for &(u, v, p) in &unwrapped {
                    lookup.entry(q2(Vec2::new(u as f32, v as f32))).or_insert(p);
                }
                let mut bnd = HashSet::new();
                collect_boundary_edge_keys(&outer_uv, &mut bnd);
                let base_tris = triangulate_polygon_with_holes(&outer_uv, &[]);
                let max_du = (TAU
                    / adaptive_circle_segments((major_r + minor_r) as f32, TAU as f32, 0.05).max(16)
                        as f64) as f32
                    * 1.4;
                let max_dv = (TAU
                    / adaptive_circle_segments(minor_r as f32, TAU as f32, 0.05).max(12) as f64)
                    as f32
                    * 1.4;
                let refined = refine_uv_tris_interior(base_tris, &bnd, max_du, max_dv, 4);
                let mut out = Vec::with_capacity(refined.len());
                for [a, b, c] in refined {
                    let (pa_eval, n0) = from_uv(a.x as f64, a.y as f64);
                    let (pb_eval, n1) = from_uv(b.x as f64, b.y as f64);
                    let (pc_eval, n2) = from_uv(c.x as f64, c.y as f64);
                    let p0 = lookup.get(&q2(a)).copied().unwrap_or(pa_eval);
                    let p1 = lookup.get(&q2(b)).copied().unwrap_or(pb_eval);
                    let p2 = lookup.get(&q2(c)).copied().unwrap_or(pc_eval);
                    let exp = n0.add(n1).add(n2);
                    if p1.sub(p0).cross(p2.sub(p0)).dot(exp) >= 0.0 {
                        out.push(TessTri {
                            pts: [p0, p1, p2],
                            norms: [n0, n1, n2],
                        });
                    } else {
                        out.push(TessTri {
                            pts: [p0, p2, p1],
                            norms: [n0, n2, n1],
                        });
                    }
                }
                return out;
            }
        }

        // Case C: Full 360°×360° torus (unbounded or seam-only loop)
        let n_maj =
            adaptive_circle_segments((major_r + minor_r) as f32, TAU as f32, 0.05).clamp(20, 48);
        let n_min = adaptive_circle_segments(minor_r as f32, TAU as f32, 0.05).clamp(12, 32);
        let mut rows: Vec<Vec<(Vec3d, Vec3d)>> = Vec::with_capacity(n_min + 1);
        for k in 0..=n_min {
            let phi = TAU * (k as f64 / n_min as f64);
            let (sp, cp) = phi.sin_cos();
            let mut row = Vec::with_capacity(n_maj);
            for i in 0..n_maj {
                let u = TAU * (i as f64 / n_maj as f64);
                let rd = t_x.scale(u.cos()).add(t_y.scale(u.sin()));
                let pos = center
                    .add(rd.scale(major_r + minor_r * cp))
                    .add(t_ax.scale(minor_r * sp));
                row.push((pos, tor_n(rd, phi)));
            }
            rows.push(row);
        }
        stitch_torus_rows(&rows, true)
    }
}

fn stitch_torus_rows(rows: &[Vec<(Vec3d, Vec3d)>], wrap_major: bool) -> Vec<TessTri> {
    if rows.len() < 2 || rows[0].len() < 3 {
        return Vec::new();
    }
    let n_min = rows.len() - 1;
    let n_maj = rows[0].len();
    let count_i = if wrap_major { n_maj } else { n_maj - 1 };
    let mut tris = Vec::with_capacity(n_min * count_i * 2);
    for k in 0..n_min {
        for i in 0..count_i {
            let j = (i + 1) % n_maj;
            let (p00, n00) = rows[k][i];
            let (p01, n01) = rows[k][j];
            let (p11, n11) = rows[k + 1][j];
            let (p10, n10) = rows[k + 1][i];
            let exp = n00.add(n11);
            if p01.sub(p00).cross(p11.sub(p00)).dot(exp) >= 0.0 {
                tris.push(TessTri {
                    pts: [p00, p01, p11],
                    norms: [n00, n01, n11],
                });
                tris.push(TessTri {
                    pts: [p00, p11, p10],
                    norms: [n00, n11, n10],
                });
            } else {
                tris.push(TessTri {
                    pts: [p00, p11, p01],
                    norms: [n00, n11, n01],
                });
                tris.push(TessTri {
                    pts: [p00, p10, p11],
                    norms: [n00, n10, n11],
                });
            }
        }
    }
    tris
}

fn unwrap_continuous_torus_loop(
    lp: &[Vec3d],
    raw_uv: &dyn Fn(Vec3d) -> (f64, f64),
) -> Vec<(f64, f64, Vec3d)> {
    let mut out = Vec::with_capacity(lp.len());
    if lp.is_empty() {
        return out;
    }
    let (mut cu, mut cv) = raw_uv(lp[0]);
    out.push((cu, cv, lp[0]));
    for &p in &lp[1..] {
        let (ru, rv) = raw_uv(p);
        let mut du = ru - cu;
        while du > PI {
            du -= TAU;
        }
        while du < -PI {
            du += TAU;
        }
        let mut dv = rv - cv;
        while dv > PI {
            dv -= TAU;
        }
        while dv < -PI {
            dv += TAU;
        }
        cu += du;
        cv += dv;
        out.push((cu, cv, p));
    }
    out
}
