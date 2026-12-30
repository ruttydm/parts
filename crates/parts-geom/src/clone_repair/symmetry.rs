//! Mirror completion for prismatic brackets. The intact half must have one
//! connected interval per transverse slice (apart from round through-bores).
use super::{
    AlignedScan, Bore, BracketDimensions, CloneRepairReport, CloneRepairSpec, Fracture, PartKind,
    Reinforcement, finish,
};
use crate::{BoreSpec, Profile2D, Vec2, add_bore, extrude};

#[derive(Clone, Copy, Debug)]
struct Slice {
    x: f32,
    lo: f32,
    hi: f32,
}
impl Slice {
    fn width(self) -> f32 {
        self.hi - self.lo
    }
    fn mid(self) -> f32 {
        (self.lo + self.hi) * 0.5
    }
}

fn project(p: Vec2, axis: Vec2) -> Vec2 {
    Vec2::new(p.dot(axis), p.dot(axis.perp()))
}

fn sections(points: &[Vec2], axis: Vec2) -> Vec<Slice> {
    let mut pts: Vec<_> = points.iter().map(|&p| project(p, axis)).collect();
    pts.sort_unstable_by(|a, b| a.x.total_cmp(&b.x));
    let bin = (pts.last().unwrap().x - pts[0].x) / 240.;
    let mut out: Vec<Slice> = Vec::new();
    for p in pts {
        if let Some(last) = out.last_mut()
            && p.x - last.x <= bin
        {
            last.lo = last.lo.min(p.y);
            last.hi = last.hi.max(p.y);
        } else {
            out.push(Slice {
                x: p.x,
                lo: p.y,
                hi: p.y,
            });
        }
    }
    out
}

/// Prefer long straight edges near the major PCA axis. This removes the
/// bias of an off-axis ear before finding the surviving parallel shoulders.
fn longitudinal(pts: &[Vec2], major: Vec2) -> Vec2 {
    let mut hull = Vec::new();
    for reverse in [false, true] {
        let start = hull.len();
        for i in 0..pts.len() {
            let p = pts[if reverse { pts.len() - 1 - i } else { i }];
            while hull.len() >= start + 2 {
                let b: Vec2 = hull[hull.len() - 1];
                let a: Vec2 = hull[hull.len() - 2];
                if b.sub(a).cross(p.sub(b)) > 0. {
                    break;
                }
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    }
    if hull.is_empty() {
        return major;
    }
    hull.push(hull[0]);
    let longest = hull.windows(2).map(|p| p[1].dist(p[0])).fold(0., f32::max);
    // A diagonal spanning a broken corner has very few measured points
    // along it. Rank long hull edges by actual scan support.
    hull.windows(2)
        .filter_map(|pair| {
            let v = pair[1].sub(pair[0]);
            let axis = v.normalize();
            if v.len() < 0.1 * longest || axis.dot(major).abs() < 0.9 {
                return None;
            }
            let count = pts
                .iter()
                .filter(|p| p.sub(pair[0]).cross(axis).abs() < 0.002 * longest)
                .count();
            Some((axis, count))
        })
        .max_by_key(|p| p.1)
        .map_or(major, |p| p.0)
}

/// A long run of equal transverse sections identifies the spine. With
/// a featureless strip, a registered scan origin can disambiguate its length.
fn spine(cols: &[Slice]) -> Result<Vec2, String> {
    let first = cols[0].x;
    let last = cols.last().unwrap().x;
    let span = last - first;
    if span < 0.001 {
        return Err("#FIT! degenerate spine".into());
    }
    let mut best = 0.;
    let mut center = None;
    for (i, c) in cols.iter().enumerate() {
        if c.width() < 0.03 * span {
            continue;
        }
        let run = cols[i..]
            .iter()
            .take_while(|d| (d.lo - c.lo).abs().max((d.hi - c.hi).abs()) < 0.008 * span)
            .last()
            .unwrap();
        let len = run.x - c.x;
        if len > best {
            best = len;
            center = Some(Vec2::new((c.x + run.x) * 0.5, c.mid()));
        }
    }
    // A continuous straight back spanning both arms survives a shear
    // parallel to the back. Its midpoint remains observable even when
    // the two side extents are equal.
    if (last + first).abs() < 0.01 * span
        && (cols
            .iter()
            .all(|c| (c.lo - cols[0].lo).abs() < 0.005 * span)
            || cols
                .iter()
                .all(|c| (c.hi - cols[0].hi).abs() < 0.005 * span))
    {
        return Ok(Vec2::new((first + last) * 0.5, cols[cols.len() / 2].mid()));
    }
    if best > 0.9 * span || best < 0.1 * span {
        if first < 0. && last > 0. && (last + first).abs() > 0.04 * span {
            return Ok(Vec2::ZERO);
        }
        return Err("#FIT! ambiguous spine, provide spine_center".into());
    }
    center.ok_or_else(|| "#FIT! missing bracket spine".into())
}

/// Truncated bidirectional Chamfer error on the common portion. Unmatched
/// points beyond the shorter arm are the evidence of damage, not outliers
/// that should move the plane toward the broken end.
fn mirror_axis(pts: &[Vec2], center: Vec2, axis: Vec2) -> Vec2 {
    let sample: Vec<_> = pts
        .iter()
        .step_by(pts.len().div_ceil(480))
        .map(|p| p.sub(center))
        .collect();
    let mut best = (f32::INFINITY, axis);
    for angle in -16..=16 {
        let normal = axis.rotate((angle as f32 * 0.5).to_radians());
        let (lo, hi) = sample.iter().fold((0_f32, 0_f32), |(a, b), p| {
            (a.min(p.dot(normal)), b.max(p.dot(normal)))
        });
        let common = hi.min(-lo);
        if common <= 0. {
            continue;
        }
        let cap = (0.025 * common).powi(2);
        let mut cost = 0.;
        let mut count = 0;
        for &p in &sample {
            let d = p.dot(normal);
            if d.abs() > common * 0.98 {
                continue;
            }
            let reflected = p.sub(normal.scale(2. * d)).add(center);
            let start = pts.partition_point(|q| q.x < reflected.x - cap.sqrt());
            let end = pts.partition_point(|q| q.x <= reflected.x + cap.sqrt());
            cost += pts[start..end]
                .iter()
                .map(|&q| reflected.sub(q).len_sq())
                .fold(cap, f32::min);
            count += 1;
        }
        if count >= 4 && cost / (count as f32) < best.0 {
            best = (cost / count as f32, normal);
        }
    }
    best.1
}

fn simplify(chain: &[Vec2], tol: f32, out: &mut Vec<Vec2>) {
    if chain.len() < 2 {
        return;
    }
    let start = chain[0];
    let line = chain.last().unwrap().sub(start).normalize();
    let (index, dist) = chain
        .iter()
        .enumerate()
        .map(|(i, p)| (i, p.sub(start).cross(line).abs()))
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    if dist > tol && index > 0 && index < chain.len() - 1 {
        simplify(&chain[..=index], tol, out);
        simplify(&chain[index..], tol, out);
    } else {
        out.push(start);
    }
}

fn outline(half: &[Slice], tol: f32) -> Vec<Vec2> {
    let mut pts = Vec::new();
    for upper in [false, true] {
        let mut chain: Vec<_> = half
            .iter()
            .map(|c| Vec2::new(c.x, if upper { c.hi } else { c.lo }))
            .collect();
        chain.extend(
            half.iter()
                .rev()
                .filter(|c| c.x < 0.)
                .map(|c| Vec2::new(-c.x, if upper { c.hi } else { c.lo })),
        );
        if upper {
            chain.reverse();
        }
        simplify(&chain, tol, &mut pts);
        pts.push(*chain.last().unwrap());
    }
    pts
}

fn mirrored_bores(bores: &[Bore], axis: Vec2, offset: f32) -> Vec<Bore> {
    let mut result: Vec<Bore> = Vec::new();
    for b in bores {
        let mut center = project(b.center_mm, axis);
        center.x -= offset;
        for x in [center.x, -center.x] {
            let p = Vec2::new(x, center.y);
            if !result
                .iter()
                .any(|q| q.center_mm.dist(p) < 0.5 * b.diameter_mm)
            {
                result.push(Bore { center_mm: p, ..*b });
            }
        }
    }
    result
}

/// Detect an arm snapped parallel to the spine, where the base still
/// reaches both ends. Integrate the missing strips to locate the shear.
fn arm_loss(cols: &[Slice], offset: f32, span: f32) -> Option<(Vec2, f32)> {
    let mut moment = Vec2::ZERO;
    let mut area = 0.;
    let mut sign = 0.;
    for pair in cols.windows(2) {
        let c = pair[0];
        let x = c.x - offset;
        if x < 0. {
            continue;
        }
        let other = cols.iter().min_by(|a, b| {
            (a.x - offset + x)
                .abs()
                .total_cmp(&(b.x - offset + x).abs())
        })?;
        if (other.x - offset + x).abs() > 0.03 * span {
            continue;
        }
        let dx = pair[1].x - c.x;
        for (deficit, y, side) in [(other.hi - c.hi, c.hi, 1.), (c.lo - other.lo, c.lo, -1.)] {
            if deficit > 0.02 * span {
                let w = dx * deficit;
                area += w;
                moment = moment.add(Vec2::new(c.x + dx * 0.5, y).scale(w));
                sign += side * w;
            }
        }
    }
    (area > 0.005 * span * span && sign.abs() > 0.8 * area)
        .then(|| (moment.scale(1. / area), sign.signum()))
}

pub(super) fn repair(
    scan: &AlignedScan,
    bores: &[Bore],
    spec: &CloneRepairSpec,
) -> Result<CloneRepairReport, String> {
    let outside: Vec<_> = scan
        .points
        .iter()
        .copied()
        .filter(|p| {
            bores
                .iter()
                .all(|b| p.dist(b.center_mm) > 0.5 * b.diameter_mm + 0.12)
        })
        .collect();
    if outside.len() < 4 {
        return Err("#FIT! insufficient bracket perimeter".into());
    }
    let initial = longitudinal(&outside, scan.major_axis);
    let pivot = if let Some(p) = spec.spine_center {
        Vec2::new(p.dot(scan.x_axis), p.dot(scan.y_axis))
    } else {
        let c = spine(&sections(&outside, initial))?;
        initial.scale(c.x).add(initial.perp().scale(c.y))
    };
    let mut axis = mirror_axis(&outside, pivot, initial);
    let (mut lo, mut hi) = (0_f32, 0_f32);
    for p in &outside {
        let d = p.sub(pivot).dot(axis);
        lo = lo.min(d);
        hi = hi.max(d);
    }
    if hi > -lo {
        axis = axis.scale(-1.);
        (lo, hi) = (-hi, -lo);
    }
    if hi <= 0. {
        return Err("#FIT! mirror plane outside scan".into());
    }
    let mut shear = None;
    if hi > -lo * 0.98 {
        for candidate in [axis, axis.scale(-1.)] {
            if let Some(loss) = arm_loss(&sections(&outside, candidate), pivot.dot(candidate), -lo)
            {
                if shear.is_some() {
                    return Err("#FIT! conflicting arm fractures".into());
                }
                if candidate.dot(axis) < 0. {
                    (lo, hi) = (-hi, -lo);
                }
                shear = Some(loss);
                axis = candidate;
            }
        }
        if shear.is_none() {
            return Err("#FIT! no distinct broken arm across spine".into());
        }
    }
    let offset = pivot.dot(axis);
    let cols = sections(&outside, axis);
    let mut half: Vec<_> = cols
        .iter()
        .map(|c| Slice {
            x: c.x - offset,
            ..*c
        })
        .filter(|c| c.x <= 0.)
        .collect();
    if half.len() < 2 {
        return Err("#FIT! insufficient intact sections".into());
    }
    let mut neck = *half.last().unwrap();
    if neck.width() < 0.001 {
        return Err("#FIT! missing transverse spine samples".into());
    }
    if neck.x < 0. {
        neck.x = 0.;
        half.push(neck);
    }
    let top = half.iter().map(|s| s.hi).fold(f32::NEG_INFINITY, f32::max);
    let bottom = half.iter().map(|s| s.lo).fold(f32::INFINITY, f32::min);
    let width = top - bottom;
    let before = neck.width();
    let mut after = before;
    if spec.reinforce {
        // Widen the web in-plane up to the shoulder. Leave the mounting
        // pads unchanged, including the keep-out around each hole.
        after = (1.2 * before).min(width);
        if after <= before {
            return Err("#FIT! no in-plane shoulder clearance for a wider neck".into());
        }
        for c in half.iter_mut().rev() {
            if (c.width() - before).abs() > 0.05 * before {
                break;
            }
            let delta = (after - before) * 0.5;
            let target = (c.width() + 2. * delta).min(width);
            c.lo = (c.lo - delta).max(bottom).min(top - target);
            c.hi = c.lo + target;
        }
    }
    let h = scan.thickness_mm;
    let lever = shear.map_or(-lo - hi, |(p, _)| (p.x - offset).abs());
    let reinforcement = Reinforcement::bending(spec.load_n * lever, h, before, after);
    let polygon = outline(&half, (-lo * 0.004).max(0.01));
    let profile = Profile2D::polygon(&polygon);
    let mut solid = extrude(&profile, h, "replacement")?;
    let positions = profile
        .outer
        .points
        .iter()
        .map(|p| format!("({} mm, {} mm)", p.x, p.y))
        .collect::<Vec<_>>()
        .join(", ");
    let mut body = format!("    extrude(polygon([{positions}]), {h} mm)\n");
    let holes = mirrored_bores(bores, axis, offset);
    for (i, b) in holes.iter().enumerate() {
        let (x, y, d) = (b.center_mm.x, b.center_mm.y, b.diameter_mm);
        solid = add_bore(&solid, BoreSpec::through(format!("mount_{i}"), [x, y], d))?;
        body.push_str(&format!(
            "    mount_{i} = bore({d} mm, at: ({x} mm, {y} mm), depth: through)\n"
        ));
    }
    let (mesh, parts_source) = finish(solid, body)?;
    let normal = scan.direction(axis);
    let (position, fracture_axis) = match shear {
        Some((p, side)) => (p, axis.perp().scale(side)),
        None => (Vec2::new(offset + hi, cols.last().unwrap().mid()), axis),
    };
    let fracture = Fracture {
        normal: scan.direction(fracture_axis),
        centroid_mm: scan.mid_plane(axis.scale(position.x).add(axis.perp().scale(position.y))),
        sector: None,
    };
    let bracket = BracketDimensions {
        mirror_normal: normal,
        mirror_offset_mm: offset,
        bores: holes,
        span_mm: -2. * lo,
        width_mm: width,
    };
    Ok(CloneRepairReport {
        part_kind: PartKind::SymmetricBracket,
        thickness_mm: h,
        gear: None,
        bracket: Some(bracket),
        fracture,
        reinforcement,
        mesh,
        parts_source,
    })
}
