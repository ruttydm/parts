use super::{Frame, MoldPolymer, PartingLine, component, triangles};
use parts_geom::{SceneMesh, Vec3};
use serde::Serialize;
#[derive(Clone, Debug, Serialize)]
pub struct CoolingChannelPlan {
    pub channels: Vec<Vec<Vec3>>,
    pub diameter_mm: f32,
    pub min_wall_clearance_mm: f32,
    pub cooling_time_s: f32,
}
/// Each segment is bounded by the highest/lowest triangle in its expanded
/// XY footprint. Both endpoints satisfy this bound, hence so does the line.
pub fn plan_conformal_cooling(
    scene: &SceneMesh,
    line: &PartingLine,
    dia: f32,
    conformal: bool,
    wall: f32,
    polymer: MoldPolymer,
) -> Result<CoolingChannelPlan, String> {
    route(scene, line, dia, conformal, wall, polymer, None)
}

/// In the compiled tool, run out to both stock faces and reserve space for
/// the through sprue. The standalone planner uses a two-diameter overrun.
pub(super) fn route(
    scene: &SceneMesh,
    line: &PartingLine,
    dia: f32,
    conformal: bool,
    wall: f32,
    polymer: MoldPolymer,
    stock: Option<(f32, f32)>,
) -> Result<CoolingChannelPlan, String> {
    if !dia.is_finite() || dia <= 0. || !wall.is_finite() || wall <= 0. {
        return Err("#UNIT! invalid cooling dimensions".into());
    }
    let m = component(scene, Some(line.part_id))?;
    let frame = Frame::new(line.pull);
    let b = frame.bounds(&m);
    let mut channels = vec![];
    let margin = 2. * dia;
    let n = (b.size().y / (3. * dia)).ceil().max(1.) as usize;
    let steps = if conformal {
        (b.size().x / dia).ceil().max(2.) as usize
    } else {
        1
    };
    if n.saturating_mul(steps) > 10000 {
        return Err("#UNIT! channel resolution too fine".into());
    }
    let overrun = stock.map_or(margin, |(edge, _)| edge);
    let dx = (b.size().x + 2. * overrun) / steps as f32;
    let bounds: Vec<_> = triangles(&m)
        .map(|(_, p, _)| {
            let [a, b, c] = p.map(|v| frame.local(v));
            (a.min(b).min(c), a.max(b).max(c))
        })
        .collect();
    let mut previous = f32::NEG_INFINITY;
    for i in 0..n {
        let mut y = b.min.y + b.size().y * (i as f32 + 0.5) / n as f32;
        if let Some((_, sprue_y)) = stock {
            let keepout = dia * 0.5 + 1.8 + 1.5;
            if (y - sprue_y).abs() < keepout {
                let Some(candidate) = [sprue_y - keepout, sprue_y + keepout]
                    .into_iter()
                    .filter(|&v| v >= b.min.y && v <= b.max.y && v - previous > dia + 1.)
                    .min_by(|a, b| (a - y).abs().total_cmp(&(b - y)))
                else {
                    continue;
                };
                y = candidate;
            }
        }
        if y - previous < dia + 1. {
            continue;
        }
        previous = y;
        let mut top = vec![];
        let mut bottom = vec![];
        for j in 0..=steps {
            let x = b.min.x - overrun + j as f32 * dx;
            let mut hi = line.offset_mm;
            let mut lo = hi;
            for &(a, c) in &bounds {
                if a.x <= x + dx + margin
                    && c.x >= x - dx - margin
                    && a.y <= y + margin
                    && c.y >= y - margin
                {
                    hi = hi.max(c.z);
                    lo = lo.min(a.z)
                }
            }
            top.push(frame.world(Vec3::new(x, y, hi + margin)));
            bottom.push(frame.world(Vec3::new(x, y, lo - margin)));
        }
        channels.extend([top, bottom]);
    }
    if channels.is_empty() {
        return Err("#WALL! no cooling passage clears the sprue".into());
    }
    let (_, alpha, melt, mold, eject) = polymer.properties();
    let cooling_time_s = wall.powi(2) / (std::f32::consts::PI.powi(2) * alpha)
        * (4. / std::f32::consts::PI * (melt - mold) / (eject - mold)).ln();
    Ok(CoolingChannelPlan {
        channels,
        diameter_mm: dia,
        min_wall_clearance_mm: margin - dia / 2.,
        cooling_time_s,
    })
}
