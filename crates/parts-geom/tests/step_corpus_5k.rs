use parts_geom::{
    AnalyticSurface, BRepSolid, BoreSpec, LoftSection, Profile2D, ThreadSpec, Vec2, add_bore,
    boolean_intersect, boolean_subtract, boolean_union, box_solid, build_geared_latch_brep,
    cone_solid, cylinder_solid, draft_extrude, export_brep_step, extrude, fillet_top_bottom_edges,
    helical_thread, involute_gear_2d, load_external_cad, loft, revolve, rotate_xyz, shell_solid,
    sphere_solid, subtract_2d, sweep_helix, torus_solid, translate, variable_fillet_extrude,
};
use std::collections::{BTreeMap, BTreeSet};
use std::f32::consts::TAU;
use std::fs;
use std::path::PathBuf;
use std::process::Command;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

/// Deterministic SplitMix64 PRNG so the 5,000-case corpus is 100% reproducible across machines.
struct Rng64 {
    state: u64,
}

impl Rng64 {
    fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn f32_01(&mut self) -> f32 {
        ((self.next_u64() >> 40) as f32) / ((1u32 << 24) as f32)
    }

    fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.f32_01()
    }

    fn usize_mod(&mut self, m: usize) -> usize {
        (self.next_u64() as usize) % m
    }
}

/// Family 1: Extruded multi-hole plates & brackets
fn gen_family_1_extruded(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f01_ext_{idx:03}");
    let h = rng.range(3.0, 22.0);
    match idx % 5 {
        0 => {
            let w = rng.range(30.0, 90.0);
            let d = rng.range(20.0, 60.0);
            let r = rng.range(2.0, (d * 0.25).min(8.0));
            let mut p = Profile2D::rounded_rect(w, d, r);
            let hole_d = rng.range(3.0, (d * 0.22).min(8.0));
            let hx = w * 0.30;
            let hy = d * 0.26;
            p = subtract_2d(&p, &Profile2D::circle(hole_d).translate(-hx, -hy));
            p = subtract_2d(&p, &Profile2D::circle(hole_d).translate(hx, hy));
            extrude(&p, h, &name)
        }
        1 => {
            let len = rng.range(32.0, 75.0);
            let w = rng.range(10.0, 22.0);
            let off = (len - w) * 0.42;
            let bore_d = rng.range(3.0, (w * 0.48).min(off * 1.25).max(3.2));
            let mut s = extrude(&Profile2D::slot(len, w), h, &name)?;
            s = add_bore(&s, BoreSpec::through("b0", [-off, 0.0], bore_d))?;
            add_bore(&s, BoreSpec::through("b1", [off, 0.0], bore_d))
        }
        2 => {
            let opening = rng.range(12.0, 32.0);
            let depth = rng.range(12.0, 28.0);
            let wall = rng.range(3.0, 7.0);
            extrude(&Profile2D::c_jaw(opening, depth, wall), h, &name)
        }
        3 => {
            let w = rng.range(40.0, 80.0);
            let sh = rng.range(12.0, 30.0);
            let r = rng.range(8.0, (w * 0.32).min(20.0));
            extrude(&Profile2D::arch_profile(w, sh, r), h, &name)
        }
        _ => {
            let sides = 5 + rng.usize_mod(4);
            let rad = rng.range(10.0, 28.0);
            let pts: Vec<Vec2> = (0..sides)
                .map(|k| {
                    let a = (k as f32 / sides as f32) * TAU;
                    Vec2::new(rad * a.cos(), rad * a.sin())
                })
                .collect();
            let hole_d = rng.range(3.0, rad * 0.65);
            let p = subtract_2d(&Profile2D::polygon(&pts), &Profile2D::circle(hole_d));
            extrude(&p, h, &name)
        }
    }
}

/// Family 2: Revolved stepped shafts, bushings, cones, spheres & tori
fn gen_family_2_revolved(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f02_rev_{idx:03}");
    match idx % 5 {
        0 => {
            let r1 = rng.range(8.0, 18.0);
            let r2 = rng.range(4.0, r1 - 1.5);
            let h1 = rng.range(3.0, 10.0);
            let h2 = h1 + rng.range(8.0, 22.0);
            let prof = [
                (0.0, 0.0),
                (r1, 0.0),
                (r1, h1),
                (r2, h1),
                (r2, h2),
                (0.0, h2),
            ];
            revolve(&prof, 360.0, &name)
        }
        1 => {
            let r_in = rng.range(3.0, 7.0);
            let r_mid = r_in + rng.range(2.5, 6.0);
            let r_flange = r_mid + rng.range(2.5, 6.0);
            let hf = rng.range(2.0, 5.0);
            let ht = hf + rng.range(6.0, 16.0);
            let prof = [
                (r_in, 0.0),
                (r_flange, 0.0),
                (r_flange, hf),
                (r_mid, hf),
                (r_mid, ht),
                (r_in, ht),
            ];
            revolve(&prof, 360.0, &name)
        }
        2 => {
            let r_in = rng.range(5.0, 12.0);
            let r_out = r_in + rng.range(3.0, 9.0);
            let h = rng.range(5.0, 16.0);
            let sweep = rng.range(90.0, 300.0);
            revolve(
                &[(r_in, 0.0), (r_out, 0.0), (r_out, h), (r_in, h)],
                sweep,
                &name,
            )
        }
        3 => {
            let db = rng.range(10.0, 32.0);
            let dt = if idx % 10 == 3 {
                0.0
            } else {
                rng.range(4.0, db * 0.8)
            };
            let h = rng.range(8.0, 28.0);
            cone_solid(db, dt, h, &name)
        }
        _ => {
            if idx.is_multiple_of(2) {
                sphere_solid(rng.range(8.0, 30.0), &name)
            } else {
                let minor = rng.range(3.0, 8.0);
                let major = minor + rng.range(6.0, 24.0);
                torus_solid(major, minor, &name)
            }
        }
    }
}

/// Family 3: 3D Boolean Unions (intersecting boxes, shifted flanges, rotated blocks & cylinders)
fn gen_family_3_bool_union(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f03_uni_{idx:03}");
    match idx % 3 {
        0 => {
            let w = rng.range(14.0, 28.0);
            let d = rng.range(14.0, 28.0);
            let h = rng.range(10.0, 22.0);
            let a = box_solid(w, d, h, "a")?;
            let dx = rng.range(w * 0.25, w * 0.65);
            let dy = rng.range(-d * 0.25, d * 0.25);
            let dz = rng.range(1.5, h * 0.45);
            let b = translate(&box_solid(w * 0.8, d * 0.75, h * 0.8, "b")?, dx, dy, dz);
            boolean_union(&a, &b, &name)
        }
        1 => {
            let w = rng.range(18.0, 32.0);
            let d = rng.range(14.0, 24.0);
            let h = rng.range(8.0, 16.0);
            let a = box_solid(w, d, h, "plate")?;
            let cyl_d = rng.range(6.0, d * 0.65);
            let cyl_h = h + rng.range(4.0, 12.0);
            let cx = rng.range(-w * 0.18, w * 0.18);
            let cy = rng.range(-d * 0.12, d * 0.12);
            let b = translate(&cylinder_solid(cyl_d, cyl_h, "boss")?, cx, cy, 1.0);
            boolean_union(&a, &b, &name)
        }
        _ => {
            let w = rng.range(14.0, 24.0);
            let h = rng.range(10.0, 18.0);
            let a = box_solid(w, w, h, "base")?;
            let rz = rng.range(15.0, 75.0);
            let b = translate(
                &rotate_xyz(
                    &box_solid(w * 0.85, w * 0.85, h * 0.85, "rot")?,
                    0.0,
                    0.0,
                    rz,
                ),
                rng.range(-2.0, 2.0),
                rng.range(-2.0, 2.0),
                rng.range(1.5, h * 0.4),
            );
            boolean_union(&a, &b, &name)
        }
    }
}

/// Family 4: 3D Boolean Subtractions (analytic bores, tilted cross-bores, corner notches, cavities)
fn gen_family_4_bool_subtract(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f04_sub_{idx:03}");
    match idx % 4 {
        0 => {
            // Analytic fast-path Z through-bore subtraction
            let w = rng.range(22.0, 42.0);
            let d = rng.range(20.0, 36.0);
            let h = rng.range(8.0, 18.0);
            let a = box_solid(w, d, h, "block")?;
            let bore_d = rng.range(4.0, d.min(w) * 0.45);
            let cx = rng.range(-w * 0.12, w * 0.12);
            let cy = rng.range(-d * 0.12, d * 0.12);
            let b = translate(&cylinder_solid(bore_d, h + 6.0, "drill")?, cx, cy, -3.0);
            boolean_subtract(&a, &b, &name)
        }
        1 => {
            // Corner notch subtraction
            let w = rng.range(18.0, 34.0);
            let d = rng.range(18.0, 34.0);
            let h = rng.range(10.0, 22.0);
            let a = box_solid(w, d, h, "body")?;
            let nw = rng.range(w * 0.35, w * 0.65);
            let nd = rng.range(d * 0.35, d * 0.65);
            let nh = rng.range(h * 0.4, h * 0.75);
            let b = translate(
                &box_solid(nw, nd, nh + 3.0, "notch")?,
                w * 0.5 - nw * 0.3,
                d * 0.5 - nd * 0.3,
                h - nh,
            );
            boolean_subtract(&a, &b, &name)
        }
        2 => {
            // Tilted cross-bore subtraction
            let w = rng.range(22.0, 32.0);
            let h = rng.range(14.0, 22.0);
            let a = box_solid(w, w, h, "cube")?;
            let cd = rng.range(5.0, 9.0);
            let rx = rng.range(14.0, 32.0);
            let ry = rng.range(-25.0, 25.0);
            let cyl = translate(
                &rotate_xyz(&cylinder_solid(cd, h * 3.0, "tilt")?, rx, ry, 0.0),
                0.0,
                0.0,
                -h,
            );
            boolean_subtract(&a, &cyl, &name)
        }
        _ => {
            // Internal blind cavity subtraction
            let w = rng.range(22.0, 36.0);
            let d = rng.range(20.0, 32.0);
            let h = rng.range(12.0, 22.0);
            let wall = rng.range(2.5, 4.5);
            let a = box_solid(w, d, h, "housing")?;
            let b = translate(
                &box_solid(w - 2.0 * wall, d - 2.0 * wall, h, "pocket")?,
                0.0,
                0.0,
                wall,
            );
            boolean_subtract(&a, &b, &name)
        }
    }
}

/// Family 5: 3D Boolean Intersections (overlapping shifted boxes, rotated wedges, box ∩ cylinder)
fn gen_family_5_bool_intersect(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f05_int_{idx:03}");
    match idx % 3 {
        0 => {
            let w = rng.range(16.0, 30.0);
            let d = rng.range(16.0, 30.0);
            let h = rng.range(12.0, 24.0);
            let a = box_solid(w, d, h, "a")?;
            let dx = rng.range(w * 0.15, w * 0.45);
            let dy = rng.range(-d * 0.35, d * 0.35);
            let dz = rng.range(1.5, h * 0.35);
            let b = translate(&box_solid(w, d, h, "b")?, dx, dy, dz);
            boolean_intersect(&a, &b, &name)
        }
        1 => {
            let w = rng.range(18.0, 28.0);
            let h = rng.range(12.0, 20.0);
            let a = box_solid(w, w, h, "a")?;
            let rz = rng.range(20.0, 70.0);
            let b = translate(
                &rotate_xyz(&box_solid(w * 0.9, w * 0.9, h + 4.0, "b")?, 0.0, 0.0, rz),
                0.0,
                0.0,
                -2.0,
            );
            boolean_intersect(&a, &b, &name)
        }
        _ => {
            let w = rng.range(18.0, 28.0);
            let h = rng.range(12.0, 20.0);
            let a = box_solid(w, w, h, "box")?;
            let cd = rng.range(w * 0.72, w * 0.96);
            let b = translate(&cylinder_solid(cd, h + 4.0, "cyl")?, 0.0, 0.0, -2.0);
            boolean_intersect(&a, &b, &name)
        }
    }
}

/// Family 6: Helical ISO 68-1 metric threads (external & internal) and helical springs
fn gen_family_6_helical(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f06_hel_{idx:03}");
    match idx % 3 {
        0 => {
            // Standard ISO metric external threads (M6..M24)
            let table: [(f32, f32); 6] = [
                (6.0, 1.0),
                (8.0, 1.25),
                (10.0, 1.5),
                (12.0, 1.75),
                (16.0, 2.0),
                (20.0, 2.5),
            ];
            let (maj, pitch) = table[idx % table.len()];
            let turns = rng.range(2.0, 4.0).round();
            let length = pitch * (turns + 2.2) + rng.range(0.5, 2.5);
            let spec = ThreadSpec {
                major_d: maj,
                pitch,
                length,
                turns: Some(turns),
                external: true,
                lead_in_chamfer: idx.is_multiple_of(2),
            };
            helical_thread(&spec, &name)
        }
        1 => {
            // Internal ISO metric thread collar/nut
            let maj = rng.range(8.0, 22.0);
            let pitch = rng.range(1.25, 2.5);
            let turns = rng.range(2.0, 3.0).round();
            let length = pitch * (turns + 2.4);
            let spec = ThreadSpec {
                major_d: maj,
                pitch,
                length,
                turns: Some(turns),
                external: false,
                lead_in_chamfer: true,
            };
            helical_thread(&spec, &name)
        }
        _ => {
            // Helical coil spring or square auger sweep
            let r_helix = rng.range(5.0, 16.0);
            let r_wire = rng.range(0.6, (r_helix * 0.25).min(2.2));
            let pitch = rng.range(r_wire * 2.6, r_wire * 5.0);
            let turns = rng.range(1.25, 3.25);
            let sec: Vec<(f32, f32)> = if idx.is_multiple_of(2) {
                (0..8)
                    .map(|k| {
                        let a = (k as f32 / 8.0) * TAU;
                        (r_wire * a.cos(), r_wire * a.sin())
                    })
                    .collect()
            } else {
                vec![
                    (-r_wire, -r_wire * 0.7),
                    (r_wire, -r_wire * 0.7),
                    (r_wire, r_wire * 0.7),
                    (-r_wire, r_wire * 0.7),
                ]
            };
            sweep_helix(&sec, r_helix, pitch, turns, &name)
        }
    }
}

/// Family 7: Multi-section B-rep Lofts (square-to-round, twisted prisms, analytic cones, 3-section ducts)
fn gen_family_7_lofts(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f07_lft_{idx:03}");
    match idx % 4 {
        0 => {
            // Analytic concentric circle-to-circle cone/cylinder loft
            let d0 = rng.range(12.0, 36.0);
            let d1 = rng.range(8.0, 32.0);
            let h = rng.range(8.0, 30.0);
            loft(
                &[
                    LoftSection::new(Profile2D::circle(d0), 0.0),
                    LoftSection::new(Profile2D::circle(d1), h),
                ],
                &name,
            )
        }
        1 => {
            // Square-to-circle transition duct
            let w = rng.range(16.0, 36.0);
            let d = rng.range(10.0, 26.0);
            let h = rng.range(12.0, 32.0);
            loft(
                &[
                    LoftSection::new(Profile2D::rect(w, w * rng.range(0.7, 1.2)), 0.0),
                    LoftSection {
                        profile: Profile2D::circle(d),
                        z: h,
                        offset_xy: [rng.range(-4.0, 4.0), rng.range(-4.0, 4.0)],
                        rot_deg: 0.0,
                        scale: 1.0,
                    },
                ],
                &name,
            )
        }
        2 => {
            // 3-section twisted ergonomic housing loft
            let w = rng.range(18.0, 34.0);
            let d = rng.range(14.0, 28.0);
            let h1 = rng.range(6.0, 14.0);
            let h2 = h1 + rng.range(6.0, 16.0);
            let s0 = LoftSection::new(Profile2D::rounded_rect(w, d, 3.0), 0.0);
            let s1 = LoftSection {
                profile: Profile2D::rounded_rect(w, d, 4.0),
                z: h1,
                offset_xy: [rng.range(-3.0, 3.0), rng.range(-3.0, 3.0)],
                rot_deg: rng.range(-18.0, 18.0),
                scale: rng.range(0.75, 1.25),
            };
            let s2 = LoftSection {
                profile: Profile2D::circle(w.min(d) * rng.range(0.55, 0.9)),
                z: h2,
                offset_xy: [rng.range(-3.0, 3.0), rng.range(-3.0, 3.0)],
                rot_deg: 0.0,
                scale: 1.0,
            };
            loft(&[s0, s1, s2], &name)
        }
        _ => {
            // Rotated polygon-to-polygon twisted tower
            let w = rng.range(14.0, 28.0);
            let h = rng.range(12.0, 28.0);
            let s0 = LoftSection::new(Profile2D::rect(w, w), 0.0);
            let s1 = LoftSection {
                profile: Profile2D::rect(w, w),
                z: h,
                offset_xy: [0.0, 0.0],
                rot_deg: rng.range(10.0, 38.0),
                scale: rng.range(0.55, 1.15),
            };
            loft(&[s0, s1], &name)
        }
    }
}

/// Family 8: Drafted Extrusions (`-12°..+12°` across circles, rects, rounded rects, polygons)
fn gen_family_8_drafts(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f08_drf_{idx:03}");
    let h = rng.range(6.0, 20.0);
    let raw_deg = rng.range(1.5, 12.0);
    let draft_deg = if idx.is_multiple_of(2) {
        raw_deg
    } else {
        -raw_deg
    };
    match idx % 4 {
        0 => {
            let min_d = 2.0 * h * raw_deg.to_radians().tan() + 6.0;
            let d = rng.range(min_d, min_d + 24.0);
            draft_extrude(&Profile2D::circle(d), h, draft_deg, &name)
        }
        1 => {
            let min_w = 2.0 * h * raw_deg.to_radians().tan() + 8.0;
            let w = rng.range(min_w, min_w + 26.0);
            let d = rng.range(min_w, min_w + 20.0);
            draft_extrude(&Profile2D::rect(w, d), h, draft_deg, &name)
        }
        2 => {
            let min_w = 2.0 * h * raw_deg.to_radians().tan() + 12.0;
            let w = rng.range(min_w, min_w + 24.0);
            let d = rng.range(min_w, min_w + 18.0);
            let r = rng.range(2.5, (d * 0.22).min(6.0));
            draft_extrude(&Profile2D::rounded_rect(w, d, r), h, draft_deg, &name)
        }
        _ => {
            let min_r = h * raw_deg.to_radians().tan() + 6.0;
            let rad = rng.range(min_r, min_r + 16.0);
            let sides = 5 + rng.usize_mod(4);
            let pts: Vec<Vec2> = (0..sides)
                .map(|k| {
                    let a = (k as f32 / sides as f32) * TAU;
                    Vec2::new(rad * a.cos(), rad * a.sin())
                })
                .collect();
            draft_extrude(&Profile2D::polygon(&pts), h, draft_deg, &name)
        }
    }
}

/// Family 9: Shelled Enclosures (single & multi-face) and Constant/Variable Filleted Housings
fn gen_family_9_shell_fillet(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f09_shf_{idx:03}");
    match idx % 5 {
        0 => {
            // Single-face open-top shelled rounded box
            let w = rng.range(28.0, 64.0);
            let d = rng.range(22.0, 48.0);
            let h = rng.range(12.0, 28.0);
            let r = rng.range(3.0, 7.0);
            let t = rng.range(1.8, 3.5);
            let base = extrude(&Profile2D::rounded_rect(w, d, r), h, "raw")?;
            shell_solid(&base, t, &["top"], &name)
        }
        1 => {
            // Multi-face open shelling: `["top", "front"]`
            let w = rng.range(26.0, 54.0);
            let d = rng.range(22.0, 42.0);
            let h = rng.range(12.0, 24.0);
            let t = rng.range(2.0, 3.8);
            let base = box_solid(w, d, h, "raw")?;
            shell_solid(&base, t, &["top", "front"], &name)
        }
        2 => {
            // Open-ended hollow tube: `["top", "bottom"]`
            let w = rng.range(24.0, 50.0);
            let d = rng.range(20.0, 40.0);
            let h = rng.range(10.0, 30.0);
            let t = rng.range(2.0, 4.0);
            let base = if idx.is_multiple_of(2) {
                cylinder_solid(w, h, "raw")?
            } else {
                extrude(&Profile2D::rounded_rect(w, d, 4.0), h, "raw")?
            };
            shell_solid(&base, t, &["top", "bottom"], &name)
        }
        3 => {
            // Variable-radius rolling-ball fillet extrusion
            let w = rng.range(26.0, 54.0);
            let d = rng.range(20.0, 42.0);
            let h = rng.range(12.0, 26.0);
            let r_s = rng.range(1.0, 2.5);
            let r_e = rng.range(2.6, (h * 0.35).min(5.0));
            let prof = Profile2D::rounded_rect(w, d, 4.0);
            variable_fillet_extrude(&prof, h, r_s, r_e, &name)
        }
        _ => {
            // Constant top & bottom edge fillets on box or cylinder
            let w = rng.range(22.0, 48.0);
            let d = rng.range(20.0, 42.0);
            let h = rng.range(12.0, 24.0);
            let r_top = rng.range(1.2, (h * 0.25).min(3.5));
            let r_bot = rng.range(1.0, (h * 0.22).min(3.0));
            let base = if idx.is_multiple_of(2) {
                box_solid(w, d, h, "raw")?
            } else {
                cylinder_solid(w, h, "raw")?
            };
            fillet_top_bottom_edges(&base, r_top, r_bot, &name)
        }
    }
}

/// Family 10: Involute Spur Gears & Articulated Geared Compliant Latch Mechanisms
fn gen_family_10_gears_latch(idx: usize, rng: &mut Rng64) -> Result<BRepSolid, String> {
    let name = format!("f10_grl_{idx:03}");
    if idx < 450 {
        let teeth = 8 + (rng.usize_mod(18) as u32);
        let module_mm = rng.range(0.9, 2.6);
        let pressure_deg = if idx.is_multiple_of(5) { 14.5 } else { 20.0 };
        let r_f = (0.5 * module_mm * teeth as f32 - 1.25 * module_mm).max(1.2);
        let bore_d = if r_f > 2.0 {
            rng.range(2.0, (r_f * 1.1).min(r_f * 2.0 - 1.2))
        } else {
            0.0
        };
        let thick = rng.range(3.0, 12.0);
        let prof = involute_gear_2d(teeth, module_mm, pressure_deg, bore_d);
        extrude(&prof, thick, &name)
    } else {
        // Parametric Geared Compliant Latch Mechanism parts across full actuation stroke 0°..95°!
        let mut p = BTreeMap::new();
        p.insert("gear_module".into(), rng.range(1.3, 2.0));
        p.insert("teeth".into(), (12 + rng.usize_mod(7)) as f32);
        p.insert("wall".into(), rng.range(2.8, 4.6));
        p.insert("clearance".into(), rng.range(0.18, 0.40));
        p.insert("width".into(), rng.range(14.0, 20.0));
        let angle = rng.range(0.0, 95.0);
        let mut solids = build_geared_latch_brep(&p, angle, None);
        // Select a rotating representative part from the 7-part assembly (including latch_body, cam_gear, drive_knob!)
        let pick = (idx - 450) % solids.len();
        let mut chosen = solids.swap_remove(pick);
        chosen.name = name;
        Ok(chosen)
    }
}

fn json_escape(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"")
}

#[test]
fn step_corpus_5k_parametric_and_oracle() {
    let t_start = Instant::now();

    let family_names = [
        "01_extruded_plates",
        "02_revolved_shafts",
        "03_bool_union",
        "04_bool_subtract",
        "05_bool_intersect",
        "06_helical_threads",
        "07_multi_lofts",
        "08_draft_extrudes",
        "09_shell_fillets",
        "10_gears_and_latch",
    ];

    const PER_FAMILY: usize = 500;
    const TOTAL_CASES: usize = PER_FAMILY * 10;

    // 5 stratified indices per family -> 50 total STEP AP214 oracle validation samples
    // (For family 10, include both involute gears AND geared latch parts `450, 451, 452`!)
    let sample_indices_std: [usize; 5] = [0, 1, 2, 3, 4];
    let sample_indices_f10: [usize; 5] = [0, 1, 450, 451, 452];

    // Distribute all 5,000 (fam, idx) cases evenly across available CPU cores via round-robin
    // striping with deterministic per-(fam, idx) seeds so slow families never bottleneck a single core!
    let n_workers = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4)
        .clamp(1, 16);

    type WorkerBatch = ([usize; 10], Vec<String>, Vec<(usize, usize, BRepSolid)>);
    let worker_results: Vec<WorkerBatch> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(n_workers);
        for wid in 0..n_workers {
            handles.push(scope.spawn(move || {
                    let mut fam_passed = [0usize; 10];
                    let mut fam_failures = Vec::new();
                    let mut fam_samples = Vec::new();

                    let mut case_i = wid;
                    while case_i < TOTAL_CASES {
                        let fam = case_i / PER_FAMILY;
                        let idx = case_i % PER_FAMILY;
                        case_i += n_workers;

                        let fam_name = family_names[fam];
                        let sample_set = if fam == 9 {
                            &sample_indices_f10
                        } else {
                            &sample_indices_std
                        };

                        let seed = 0x5EED_2026_5838_u64
                            ^ ((fam as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15))
                            ^ ((idx as u64 + 1).wrapping_mul(0xBF58_476D_1CE4_E5B9));
                        let mut frng = Rng64::new(seed);

                        let res = match fam {
                            0 => gen_family_1_extruded(idx, &mut frng),
                            1 => gen_family_2_revolved(idx, &mut frng),
                            2 => gen_family_3_bool_union(idx, &mut frng),
                            3 => gen_family_4_bool_subtract(idx, &mut frng),
                            4 => gen_family_5_bool_intersect(idx, &mut frng),
                            5 => gen_family_6_helical(idx, &mut frng),
                            6 => gen_family_7_lofts(idx, &mut frng),
                            7 => gen_family_8_drafts(idx, &mut frng),
                            8 => gen_family_9_shell_fillet(idx, &mut frng),
                            9 => gen_family_10_gears_latch(idx, &mut frng),
                            _ => unreachable!(),
                        };

                        match res {
                            Ok(solid) => {
                                let topo = solid.validate_topology();
                                let bounds = solid.bounds();
                                let bounds_ok = bounds.is_valid()
                                    && bounds.min.x.is_finite()
                                    && bounds.min.y.is_finite()
                                    && bounds.min.z.is_finite()
                                    && bounds.max.x.is_finite()
                                    && bounds.max.y.is_finite()
                                    && bounds.max.z.is_finite();
                                let vol_ok = topo.volume_mm3.is_finite() && topo.volume_mm3 > 1e-3;

                                if topo.valid
                                    && topo.watertight
                                    && topo.open_edges == 0
                                    && topo.non_manifold_edges == 0
                                    && bounds_ok
                                    && vol_ok
                                {
                                    fam_passed[fam] += 1;
                                    if sample_set.contains(&idx) {
                                        fam_samples.push((fam, idx, solid));
                                    }
                                } else if fam_failures.len() < 4 {
                                    fam_failures.push(format!(
                                        "{fam_name}[{idx}] '{}': valid={} wt={} open={} nm={} vol={:.2} b={} errs={:?}",
                                        solid.name,
                                        topo.valid,
                                        topo.watertight,
                                        topo.open_edges,
                                        topo.non_manifold_edges,
                                        topo.volume_mm3,
                                        bounds_ok,
                                        topo.errors.first()
                                    ));
                                }
                            }
                            Err(e) => {
                                if fam_failures.len() < 4 {
                                    fam_failures.push(format!("{fam_name}[{idx}]: builder error: {e}"));
                                }
                            }
                        }
                    }

                    (fam_passed, fam_failures, fam_samples)
                }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("corpus worker thread"))
            .collect()
    });

    let mut total_passed = 0usize;
    let mut family_passed = [0usize; 10];
    let mut failures: Vec<String> = Vec::new();
    let mut keyed_samples: Vec<(usize, usize, BRepSolid)> = Vec::with_capacity(50);

    for (fp, ff, fs_list) in worker_results {
        for fam in 0..10 {
            family_passed[fam] += fp[fam];
            total_passed += fp[fam];
        }
        failures.extend(ff);
        keyed_samples.extend(fs_list);
    }
    keyed_samples.sort_by_key(|(fam, idx, _)| (*fam, *idx));
    let step_samples: Vec<BRepSolid> = keyed_samples.into_iter().map(|(_, _, s)| s).collect();

    let gen_elapsed = t_start.elapsed();
    let pass_pct = (total_passed as f64 / TOTAL_CASES as f64) * 100.0;
    println!(
        "\n=== 5,000-Case Parametric B-Rep Conformance Corpus ===\nPassed: {total_passed}/{TOTAL_CASES} ({pass_pct:.2}%) in {:.2}s",
        gen_elapsed.as_secs_f64()
    );
    for (fam, fam_name) in family_names.iter().enumerate() {
        println!(
            "  {fam_name:<22}: {}/{PER_FAMILY} ({:.1}%)",
            family_passed[fam],
            (family_passed[fam] as f64 / PER_FAMILY as f64) * 100.0
        );
    }
    if !failures.is_empty() {
        println!("Sample failures ({}):", failures.len());
        for f in &failures {
            println!("  - {f}");
        }
    }

    assert!(
        pass_pct >= 99.0,
        "5,000-case corpus pass rate {pass_pct:.2}% < 99.0% ({total_passed}/{TOTAL_CASES})"
    );
    assert_eq!(
        step_samples.len(),
        50,
        "expected 50 stratified STEP oracle samples across all 10 families"
    );

    // Export all 50 stratified samples to STEP AP214, reimport watertightly, and invoke Python oracle!
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let out_dir = std::env::temp_dir().join(format!("parts_step_corpus_5k_{nanos}"));
    fs::create_dir_all(&out_dir).expect("create 5k oracle temp dir");

    let step_results: Vec<(usize, String)> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(n_workers);
        for wid in 0..n_workers {
            let samples_ref = &step_samples;
            let dir_ref = &out_dir;
            handles.push(scope.spawn(move || {
                let mut local = Vec::new();
                let mut si = wid;
                while si < samples_ref.len() {
                    let solid = &samples_ref[si];
                    let orig_mesh = solid.tessellate(0.08);
                    let orig_vol = orig_mesh.parts[0].volume_mm3;
                    let orig_bounds = solid.bounds();

                    let fname = format!("{}.step", solid.name);
                    let step_path = dir_ref.join(&fname);
                    export_brep_step(std::slice::from_ref(solid), &step_path)
                        .unwrap_or_else(|e| panic!("export_brep_step('{}') failed: {e}", solid.name));

                    let reimported = load_external_cad(&step_path)
                        .unwrap_or_else(|e| panic!("load_external_cad('{}') failed: {e}", solid.name));
                    assert_eq!(reimported.parts.len(), 1);
                    assert!(
                        reimported.watertight,
                        "STEP sample '{}' failed watertight reimport",
                        solid.name
                    );
                    let re_vol = reimported.parts[0].volume_mm3;
                    let rel_vol_err = (re_vol - orig_vol).abs() / orig_vol.max(1e-3);
                    assert!(
                        rel_vol_err < 0.03,
                        "STEP sample '{}' reimport volume drift {:.2}% (orig={orig_vol:.2}, re={re_vol:.2})",
                        solid.name,
                        rel_vol_err * 100.0
                    );

                    let mut bore_diams: Vec<f32> = Vec::new();
                    let mut surf_types: BTreeSet<&'static str> = BTreeSet::new();
                    for f in &solid.faces {
                        match f.surface {
                            AnalyticSurface::Plane { .. } => {
                                surf_types.insert("PLANE");
                            }
                            AnalyticSurface::Cylinder { radius, .. } => {
                                surf_types.insert("CYLINDRICAL_SURFACE");
                                bore_diams.push(2.0 * radius);
                            }
                            AnalyticSurface::Cone { .. } => {
                                surf_types.insert("CONICAL_SURFACE");
                            }
                            AnalyticSurface::Sphere { .. } => {
                                surf_types.insert("SPHERICAL_SURFACE");
                            }
                            AnalyticSurface::Torus { .. } => {
                                surf_types.insert("TOROIDAL_SURFACE");
                            }
                        }
                    }
                    let bore_json: Vec<String> = bore_diams.iter().map(|d| format!("{d:.5}")).collect();
                    let surf_json: Vec<String> = surf_types.iter().map(|s| format!("\"{s}\"")).collect();

                    let entry = format!(
                        concat!(
                            "    {{\n",
                            "      \"name\": \"{}\",\n",
                            "      \"file\": \"{}\",\n",
                            "      \"volume_mm3\": {:.5},\n",
                            "      \"bbox_min\": [{:.5}, {:.5}, {:.5}],\n",
                            "      \"bbox_max\": [{:.5}, {:.5}, {:.5}],\n",
                            "      \"face_count\": {},\n",
                            "      \"bore_diameters_mm\": [{}],\n",
                            "      \"surface_types\": [{}]\n",
                            "    }}"
                        ),
                        json_escape(&solid.name),
                        json_escape(&fname),
                        orig_vol,
                        orig_bounds.min.x,
                        orig_bounds.min.y,
                        orig_bounds.min.z,
                        orig_bounds.max.x,
                        orig_bounds.max.y,
                        orig_bounds.max.z,
                        solid.faces.len(),
                        bore_json.join(", "),
                        surf_json.join(", "),
                    );
                    local.push((si, entry));
                    si += n_workers;
                }
                local
            }));
        }
        let mut all = Vec::with_capacity(step_samples.len());
        for h in handles {
            all.extend(h.join().expect("step worker thread"));
        }
        all.sort_by_key(|(si, _)| *si);
        all
    });
    let reimport_passed = step_results.len();
    let manifest_entries: Vec<String> = step_results.into_iter().map(|(_, e)| e).collect();

    let manifest_path = out_dir.join("manifest.json");
    let manifest_json = format!(
        "{{\n  \"parts\": [\n{}\n  ]\n}}\n",
        manifest_entries.join(",\n")
    );
    fs::write(&manifest_path, &manifest_json).expect("write 5k manifest.json");

    let oracle_script =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/oracles/step_occt_oracle.py");
    assert!(oracle_script.exists(), "missing step_occt_oracle.py");

    let output = Command::new("python3")
        .arg(&oracle_script)
        .arg(&out_dir)
        .arg("--manifest")
        .arg(&manifest_path)
        .arg("--json")
        .output()
        .expect("run python3 step_occt_oracle.py");

    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    let total_elapsed = t_start.elapsed();
    println!(
        "STEP AP214 Stratified Oracle: reimport={reimport_passed}/50, total_wall={:.2}s",
        total_elapsed.as_secs_f64()
    );

    let _ = fs::remove_dir_all(&out_dir);

    assert!(
        output.status.success(),
        "step_occt_oracle.py failed on 50 stratified samples:\nSTDOUT:\n{stdout}\nSTDERR:\n{stderr}"
    );
    assert!(
        stdout.contains("\"passed\": 50") && stdout.contains("\"failed\": 0"),
        "expected 50/50 STEP oracle passes, got:\n{stdout}"
    );
    assert!(
        total_elapsed.as_secs_f64() < 15.0,
        "5,000-case corpus + 50 STEP oracle exceeded 15s budget: {:.2}s",
        total_elapsed.as_secs_f64()
    );
}
