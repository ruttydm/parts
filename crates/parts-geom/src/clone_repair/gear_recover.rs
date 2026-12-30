//! Polar envelope and masked Fourier fundamental estimation.
use super::{AlignedScan, Bore, Fracture, GearDimensions, MissingSector, circles};
use crate::Vec2;
use std::f32::consts::TAU;

const BINS: usize = 4096;
const MODULES: [f32; 8] = [0.5, 0.8, 1., 1.25, 1.5, 2., 2.5, 3.];

fn angle(p: Vec2) -> f32 {
    p.y.atan2(p.x).rem_euclid(TAU)
}

fn envelope(pts: &[Vec2], center: Vec2) -> Vec<(f32, f32)> {
    let mut bins = vec![(0., 0.); BINS];
    for p in pts {
        let v = p.sub(center);
        let a = angle(v);
        let i = ((a * BINS as f32 / TAU) as usize) % BINS;
        if v.len() > bins[i].1 {
            bins[i] = (a, v.len());
        }
    }
    bins.retain(|&(_, r)| r > 0.);
    bins
}

fn tip_radius(bins: &[(f32, f32)]) -> f32 {
    let mut radii: Vec<_> = bins.iter().map(|&(_, r)| r).collect();
    radii.sort_unstable_by(f32::total_cmp);
    radii[radii.len() - 1 - radii.len() / 100]
}

/// Only points in the predicted working depth have weight. Center the
/// signal over those samples, not over the missing interval (zero padding
/// would leak the step at the fracture into the tooth harmonics).
fn harmonic(bins: &[(f32, f32)], tip: f32, z: u32) -> f32 {
    let m = 2. * tip / (z + 2) as f32;
    let root = tip - 2.25 * m;
    let mut n = 0.;
    let mut sum = 0.;
    let mut square = 0.;
    let mut phase = Vec2::ZERO;
    let mut signal = Vec2::ZERO;
    let mut tips = 0;
    let mut roots = 0;
    for &(a, r) in bins {
        if r < root - 0.18 * m || r > tip + 0.18 * m {
            continue;
        }
        let y = (r - root) / m;
        if y > 1.92 {
            tips += 1;
        }
        if y < 0.37 {
            roots += 1;
        }
        let (s, c) = (a * z as f32).sin_cos();
        let v = Vec2::new(c, s);
        n += 1.;
        sum += y;
        square += y * y;
        phase = phase.add(v);
        signal = signal.add(v.scale(y));
    }
    if tips < z.saturating_sub(5) || roots < 3 || n < 12. {
        return 0.;
    }
    let energy = square - sum * sum / n;
    if energy < 0.12 * n {
        return 0.;
    }
    signal.sub(phase.scale(sum / n)).len_sq() / (energy * n)
}

/// A gap between intact tip clusters is longer than the ordinary valley
/// by an integer number of pitches. Measure its midpoint independently
/// of the scan origin so sectors crossing 0° are unambiguous.
fn gap(bins: &[(f32, f32)], tip: f32, m: f32, z: u32) -> Option<(f32, u32)> {
    let pitch = TAU / z as f32;
    let mut angles: Vec<_> = bins
        .iter()
        .filter(|(_, r)| *r > tip - 0.23 * m && *r < tip + 0.22 * m)
        .map(|p| p.0)
        .collect();
    angles.sort_unstable_by(f32::total_cmp);
    angles.push(*angles.first()? + TAU);
    let mut gaps: Vec<_> = angles
        .windows(2)
        .map(|p| (p[1] - p[0], (p[1] + p[0]) * 0.5))
        .filter(|p| p.0 > 0.42 * pitch)
        .collect();
    gaps.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (big, mid) = gaps.pop()?;
    if gaps.is_empty() {
        return None;
    }
    // If a cut runs through two tips they both leave a partial cluster.
    // In that case measure the actual gap in root-or-higher coverage.
    let mut rim: Vec<_> = bins
        .iter()
        .filter(|(_, r)| *r >= tip - 2.42 * m)
        .map(|p| p.0)
        .collect();
    rim.sort_unstable_by(f32::total_cmp);
    rim.push(*rim.first()? + TAU);
    let edges = rim
        .windows(2)
        .max_by(|a, b| (a[1] - a[0]).total_cmp(&(b[1] - b[0])))?;
    let pitches = (edges[1] - edges[0]) / pitch;
    let absent = pitches.round() as u32;
    if (1..=5).contains(&absent)
        && (pitches - absent as f32).abs() < 0.20
        && (gaps.len() + 1 + absent as usize).abs_diff(z as usize) <= 1
    {
        return Some((((edges[0] + edges[1]) * 0.5).rem_euclid(TAU), absent));
    }
    let missing = ((big - gaps[gaps.len() / 2].0) / pitch).round() as u32;
    if !(1..=5).contains(&missing) || gaps.len() + 1 + missing as usize != z as usize {
        return None;
    }
    Some((mid.rem_euclid(TAU), missing))
}

pub(super) fn recover(scan: &AlignedScan, bores: &[Bore]) -> Option<(GearDimensions, Fracture)> {
    for &bore in bores {
        let bins = envelope(&scan.points, bore.center_mm);
        let tip = tip_radius(&bins);
        let Some((z, _)) = (8..=120)
            .map(|z| (z, harmonic(&bins, tip, z)))
            .filter(|&(z, score)| {
                score >= 0.14 && gap(&bins, tip, 2. * tip / (z + 2) as f32, z).is_some()
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
        else {
            continue;
        };
        let raw = 2. * tip / (z + 2) as f32;
        // Refine on the two outer circles too. Limit their leverage when
        // the fracture leaves only a short arc or noisy tooth corners.
        let mut center = bore.center_mm;
        let mut weight = 1.;
        for r in [tip, tip - 2.25 * raw] {
            let outer = circles::refine(
                &scan.points,
                Bore {
                    center_mm: bore.center_mm,
                    diameter_mm: 2. * r,
                },
                (raw * 0.09).clamp(0.08, 0.2),
            );
            if outer.center_mm.dist(bore.center_mm) < 0.08 {
                center = center.add(outer.center_mm.scale(0.5));
                weight += 0.5;
            }
        }
        center = center.scale(1. / weight);
        let bins = envelope(&scan.points, center);
        let tip = tip_radius(&bins);
        let raw = 2. * tip / (z + 2) as f32;
        let m = MODULES
            .into_iter()
            .find(|&v| (raw - v).abs() <= 0.04 * v)
            .unwrap_or(raw);
        let pitch = m * z as f32;
        let root = pitch - 2.5 * m;
        if !(0.3..=20.).contains(&m) || bore.diameter_mm >= root - 0.6 {
            continue;
        }
        let Some((mid, missing)) = gap(&bins, tip, raw, z) else {
            continue;
        };
        let sweep = TAU * missing as f32 / z as f32;
        let direction = Vec2::X.rotate(mid);
        let fracture = Fracture {
            centroid_mm: scan.mid_plane(center.add(direction.scale(root * 0.5))),
            normal: scan.direction(direction),
            sector: Some(MissingSector {
                start_deg: (mid - sweep * 0.5).rem_euclid(TAU).to_degrees(),
                sweep_deg: sweep.to_degrees(),
                missing_teeth: missing,
            }),
        };
        return Some((
            GearDimensions {
                center_mm: center,
                teeth: z,
                module_mm: m,
                pitch_diameter_mm: pitch,
                tip_diameter_mm: pitch + 2. * m,
                root_diameter_mm: root,
                bore_diameter_mm: bore.diameter_mm,
                face_width_mm: scan.thickness_mm,
            },
            fracture,
        ));
    }
    None
}
