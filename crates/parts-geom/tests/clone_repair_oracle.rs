//! Deterministic broken scans built independently of the recovery routines.
#![forbid(unsafe_code)]
use parts_geom::clone_repair::*;
use parts_geom::{Contour2D, SceneMesh, Vec2, Vec3, involute_gear_2d};
use std::fmt::Write;

fn gear_scan(z: u32, m: f32, missing: u32, start: f32, noise: f32) -> Vec<Vec3> {
    let profile = involute_gear_2d(z, m, 20., 10_f32.min(z as f32 * m * 0.25));
    let mut pts = Vec::new();
    let mut seed = 137_u32;
    let mut jitter = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        noise * (2. * seed as f32 / u32::MAX as f32 - 1.)
    };
    for (is_outer, c) in [(true, &profile.outer), (false, &profile.holes[0])] {
        for (i, &p) in c.points.iter().enumerate() {
            let q = c.points[(i + 1) % c.points.len()];
            for j in 0..6 {
                let v = p.add(q.sub(p).scale(j as f32 / 6.));
                let deg = v.y.atan2(v.x).to_degrees();
                if is_outer && (deg - start).rem_euclid(360.) < 360. * missing as f32 / z as f32 {
                    continue;
                }
                for h in [0., 4., 8.] {
                    pts.push(Vec3::new(v.x + jitter(), v.y + jitter(), h + jitter()));
                }
            }
        }
    }
    pts
}

fn assert_closed(mesh: &SceneMesh) {
    assert!(mesh.watertight && mesh.indices.len() > 30);
    assert_eq!(mesh.parts.len(), 1);
    assert!(mesh.parts[0].watertight);
    assert!(mesh.bounds.min.z.abs() < 1e-4);
}

fn check_gear(r: &CloneRepairReport) {
    let g = r.gear.as_ref().unwrap();
    let sector = r.fracture.sector.unwrap();
    println!(
        "gear {g:?}, fracture {:?}, reinforcement {:?}",
        r.fracture, r.reinforcement
    );
    assert_eq!(r.part_kind, PartKind::SpurGear);
    assert_eq!(g.teeth, 24);
    assert!((g.module_mm - 2.).abs() < 0.05);
    assert!((g.pitch_diameter_mm - 48.).abs() < 0.05);
    assert!((g.tip_diameter_mm - 52.).abs() < 0.05);
    assert!((g.root_diameter_mm - 43.).abs() < 0.05);
    assert!((g.bore_diameter_mm - 10.).abs() < 0.25);
    assert!((g.face_width_mm - 8.).abs() < 0.25);
    assert_eq!(sector.missing_teeth, 4);
    assert!((sector.start_deg - 37.5).abs() < 0.8);
    assert!((sector.sweep_deg - 60.).abs() < 0.1);
    assert_closed(&r.mesh);
    assert!(r.parts_source.starts_with("parts 3\n"));
    assert!(r.parts_source.contains("extrude(gear(24, 2 mm)"));
    assert!(r.parts_source.contains("shaft = bore("));
}

#[test]
fn four_snapped_teeth_noisy_scan() {
    let pts = gear_scan(24, 2., 4, 37.5, 0.05);
    let r = clone_and_repair_points(&pts, &CloneRepairSpec::default()).unwrap();
    check_gear(&r);
    let stronger = clone_and_repair_points(
        &pts,
        &CloneRepairSpec {
            reinforce: true,
            ..Default::default()
        },
    )
    .unwrap();
    check_gear(&stronger);
    assert!(stronger.parts_source.contains("hub = boss("));
    assert!(
        (stronger.mesh.bounds.max.z - r.mesh.bounds.max.z - stronger.reinforcement.hub_boss_h)
            .abs()
            < 0.001
    );
    assert_eq!(
        r.reinforcement.tooth_root_stress_mpa,
        stronger.reinforcement.tooth_root_stress_mpa
    );
    assert!(stronger.reinforcement.sf_gain_pct > 25.);
}

fn bracket_scan() -> Vec<Vec3> {
    let mut pts = Vec::new();
    // Two full-depth 22 x 30 pads connected by a 36 x 16 spine.
    for i in -80..=80 {
        for j in -30..=30 {
            let x = i as f32 * 0.5;
            let y = j as f32 * 0.5;
            if (x.abs() <= 18. && y.abs() > 8.) || (x.abs() - 30.).hypot(y) < 3. {
                continue;
            }
            for z in [0., 8.] {
                pts.push(Vec3::new(x, y, z));
            }
        }
    }
    for x in [-30., 30.] {
        for p in Contour2D::circle(Vec2::new(x, 0.), 3.).points {
            for z in [0., 4., 8.] {
                pts.push(Vec3::new(p.x, p.y, z));
            }
        }
    }
    pts.retain(|p| p.x <= 18.);
    pts
}

#[test]
fn asymmetric_fracture_recovers_mirrored_ear() {
    let pts = bracket_scan();
    let base = clone_and_repair_points(&pts, &CloneRepairSpec::default()).unwrap();
    let stronger = clone_and_repair_points(
        &pts,
        &CloneRepairSpec {
            reinforce: true,
            ..Default::default()
        },
    )
    .unwrap();
    for r in [&base, &stronger] {
        assert_eq!(r.part_kind, PartKind::SymmetricBracket);
        let b = r.bracket.as_ref().unwrap();
        println!(
            "bracket {b:?}, fracture {:?}, reinforcement {:?}, bounds {:?}",
            r.fracture, r.reinforcement, r.mesh.bounds
        );
        assert!(b.mirror_normal.dot(Vec3::X) > 2_f32.to_radians().cos());
        assert!(b.mirror_offset_mm.abs() < 0.5);
        assert!((r.fracture.centroid_mm.x - 18.).abs() < 0.5);
        assert_eq!(b.bores.len(), 2);
        let pitch = b.bores[0].center_mm.dist(b.bores[1].center_mm);
        assert!((pitch - 60.).abs() < 0.5);
        assert!(b.bores.iter().all(|b| (b.diameter_mm - 6.).abs() < 0.2));
        let size = r.mesh.bounds.size();
        for (a, e) in size.to_array().into_iter().zip([80., 30., 8.]) {
            assert!((a / e - 1.).abs() < 0.03);
        }
        assert_closed(&r.mesh);
        assert!(r.parts_source.contains("extrude(polygon(["));
        assert_eq!(r.parts_source.matches(" = bore(").count(), 2);
    }
    assert_eq!(base.bracket.unwrap().bores, stronger.bracket.unwrap().bores);
    assert!(stronger.reinforcement.sf_gain_pct >= 25.);
    assert!(stronger.mesh.total_mass_g > base.mesh.total_mass_g);
}

#[test]
fn ascii_ply_roundtrip() {
    let pts = gear_scan(24, 2., 4, 37.5, 0.05);
    let mut text = format!(
        "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nend_header\n",
        pts.len()
    );
    for p in pts {
        writeln!(text, "{} {} {}", p.x, p.y, p.z).unwrap();
    }
    let path = std::env::temp_dir().join(format!("parts-gear-scan-{}.ply", std::process::id()));
    std::fs::write(&path, text).unwrap();
    let result = clone_and_repair_file(&path, &CloneRepairSpec::default());
    std::fs::remove_file(path).unwrap();
    check_gear(&result.unwrap());
}

#[test]
fn rejects_missing_depth_and_nonfinite_samples() {
    assert!(align_points(&[Vec3::ZERO; 16], None).is_err());
    assert!(
        clone_and_repair_points(&[Vec3::new(f32::NAN, 0., 0.); 10], &Default::default()).is_err()
    );
}

#[test]
fn other_pitches_and_wrapped_sectors() {
    for (z, m, n) in [
        (8, 3., 1),
        (8, 3., 5),
        (16, 1.25, 2),
        (40, 1.5, 3),
        (72, 0.8, 5),
        (120, 0.5, 4),
    ] {
        let pts = gear_scan(z, m, n, 360. - 180. / z as f32, 0.);
        let spec = CloneRepairSpec {
            part_kind: Some(PartKind::SpurGear),
            ..Default::default()
        };
        let result = clone_and_repair_points(&pts, &spec).unwrap_or_else(|e| panic!("z={z}: {e}"));
        let g = result.gear.unwrap();
        assert_eq!((g.teeth, g.module_mm), (z, m));
        assert_eq!(result.fracture.sector.unwrap().missing_teeth, n);
        assert_closed(&result.mesh);
    }
}

#[test]
fn tilted_scan_with_a_cut_through_two_tips() {
    let (s, c) = 0.7_f32.sin_cos();
    let pts: Vec<_> = gear_scan(24, 2., 4, 0., 0.05)
        .into_iter()
        .map(|p| Vec3::new(p.x + 8., p.y * c - p.z * s - 7., p.z * c + p.y * s + 12.))
        .collect();
    let result = clone_and_repair_points(&pts, &Default::default()).unwrap();
    let sector = result.fracture.sector.unwrap();
    assert_eq!(sector.missing_teeth, 4);
    assert!(((sector.start_deg + 180.).rem_euclid(360.) - 180.).abs() < 1.);
    assert!((result.thickness_mm - 8.).abs() < 0.1);
    assert_closed(&result.mesh);
}

#[test]
fn binary_ply_with_color_and_reordered_properties() {
    for endian in ["big", "little"] {
        let mut bytes=format!("ply\r\nformat binary_{endian}_endian 1.0\r\nelement vertex 1\r\nproperty uchar red\r\nproperty double z\r\nproperty double x\r\nproperty double y\r\nelement face 0\r\nproperty list uchar int vertex_indices\r\nend_header\r\n").into_bytes();
        bytes.push(5);
        for x in [3_f64, 1., 2.] {
            bytes.extend(if endian == "big" {
                x.to_be_bytes()
            } else {
                x.to_le_bytes()
            });
        }
        let path = std::env::temp_dir().join(format!("parts-{}-binary.ply", std::process::id()));
        std::fs::write(&path, bytes).unwrap();
        let pts = read_points(&path);
        std::fs::remove_file(path).unwrap();
        assert_eq!(pts.unwrap(), [Vec3::new(1., 2., 3.)]);
    }
}

#[test]
fn sparse_damaged_mesh_and_stl() {
    use parts_geom::{BRepAssembly, export_stl, extrude};
    let mut profile = involute_gear_2d(24, 2., 20., 10.);
    profile
        .outer
        .points
        .retain(|p| (p.y.atan2(p.x).to_degrees() - 37.5).rem_euclid(360.) >= 60.);
    let mesh =
        BRepAssembly::to_scene_mesh("broken", &[extrude(&profile, 8., "broken").unwrap()], 0.025);
    let spec = CloneRepairSpec {
        part_kind: Some(PartKind::SpurGear),
        ..Default::default()
    };
    check_gear(&clone_and_repair_mesh(&mesh, &spec).unwrap());
    let path = std::env::temp_dir().join(format!("parts-gear-{}.stl", std::process::id()));
    export_stl(&mesh, &path).unwrap();
    let result = clone_and_repair_file(&path, &spec);
    std::fs::remove_file(path).unwrap();
    check_gear(&result.unwrap());
}

#[test]
fn flat_bracket_without_depth_uses_supplied_thickness() {
    let points: Vec<_> = bracket_scan().into_iter().filter(|p| p.z == 0.).collect();
    let spec = CloneRepairSpec {
        thickness_mm: Some(8.),
        ..Default::default()
    };
    let result = clone_and_repair_points(&points, &spec).unwrap();
    assert_eq!(result.bracket.unwrap().bores.len(), 2);
    assert_closed(&result.mesh);
}

#[test]
fn clip_with_intact_back_and_missing_upright() {
    // Cutting the whole right arm off flush leaves the X envelope unchanged.
    let mut pts = Vec::new();
    for x in -40..=40 {
        for y in -15..=15 {
            if y > -7 && x > -30 {
                continue;
            }
            for z in [0., 4.] {
                pts.push(Vec3::new(x as f32, y as f32, z));
            }
        }
    }
    let report = clone_and_repair_points(
        &pts,
        &CloneRepairSpec {
            spine_center: Some(Vec3::new(0., -11., 2.)),
            part_kind: Some(PartKind::SymmetricBracket),
            ..Default::default()
        },
    )
    .unwrap();
    assert_closed(&report.mesh);
    assert!(report.fracture.normal.dot(Vec3::Y) > 0.99);
    assert!(
        report
            .fracture
            .centroid_mm
            .sub(Vec3::new(35., -7., 2.))
            .len()
            < 1.
    );
    assert!(
        report
            .mesh
            .vertices
            .iter()
            .any(|v| v.pos[0] > 39. && v.pos[1] > 14.)
    );
}
