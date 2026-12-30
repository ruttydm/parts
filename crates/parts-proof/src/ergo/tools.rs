//! DIN 911 short-series keys, coaxial drivers and tapered soldering tips.
use super::{
    DiagnosticCode, ErgoReport,
    collision::{Hit, Obstacles},
    discovery::Socket,
    finite,
};
use parts_geom::Vec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HexKey {
    pub thread_mm: f32,
    /// Across flats. Use the circumscribed circle for the rotating stock.
    pub hex_mm: f32,
    pub short_mm: f32,
    pub long_mm: f32,
    pub engagement_mm: f32,
}

impl HexKey {
    const fn new(
        thread_mm: f32,
        hex_mm: f32,
        short_mm: f32,
        long_mm: f32,
        engagement_mm: f32,
    ) -> Self {
        Self {
            thread_mm,
            hex_mm,
            short_mm,
            long_mm,
            engagement_mm,
        }
    }

    pub fn shaft_diameter_mm(self) -> f32 {
        2. * self.hex_mm / 3_f32.sqrt()
    }
}

/// Nominal short-series arm dimensions (<https://www.fasteners.eu/standards/din/911/>).
/// DIN 912 engagement depths match the parts-lang standard socket family.
pub const DIN_911: [HexKey; 7] = [
    HexKey::new(2., 1.5, 14., 45., 1.),
    HexKey::new(2.5, 2., 16., 50., 1.1),
    HexKey::new(3., 2.5, 18., 56., 1.3),
    HexKey::new(4., 3., 20., 63., 2.),
    HexKey::new(5., 4., 25., 70., 2.5),
    HexKey::new(6., 5., 28., 80., 3.),
    HexKey::new(8., 6., 32., 90., 4.),
];

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default)]
pub struct DriverSpec {
    /// At least the circumdiameter of the socket bit.
    pub shaft_diameter_mm: f32,
    pub shaft_length_mm: f32,
    pub handle_diameter_mm: f32,
}

impl Default for DriverSpec {
    fn default() -> Self {
        Self {
            shaft_diameter_mm: 6.35,
            shaft_length_mm: 75.,
            handle_diameter_mm: 32.,
        }
    }
}

impl DriverSpec {
    pub(super) fn valid(self) -> bool {
        [
            self.shaft_diameter_mm,
            self.shaft_length_mm,
            self.handle_diameter_mm,
        ]
        .iter()
        .all(|d| d.is_finite() && *d > 0.)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FastenerAccessResult {
    pub name: String,
    pub head_mm: Vec3,
    pub axis: Vec3,
    pub key: HexKey,
    /// Longest continuous seated rotation, conservatively rounded to whole degrees.
    pub max_swing_deg: f32,
    pub swing_obstacle: Option<String>,
    pub key_axial_clear: bool,
    pub key_obstacle: Option<String>,
    pub driver_clear: bool,
    pub driver_obstacle: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SolderSite {
    pub name: String,
    pub position_mm: Vec3,
    pub normal: Vec3,
    /// Optional service direction toward the operator. Projected onto the
    /// board plane. None searches all azimuths.
    pub approach_side: Option<Vec3>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SolderAccessResult {
    pub site: SolderSite,
    pub tested_approaches: u32,
    pub clear_approaches: u32,
    pub clear_direction: Option<Vec3>,
    /// Present only if no sampled direction was clear.
    pub obstacle: Option<String>,
}

fn tangent(axis: Vec3) -> Vec3 {
    let v = if axis.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    v.sub(axis.scale(v.dot(axis))).normalize()
}

fn direction(axis: Vec3, u: Vec3, deg: f32) -> Vec3 {
    let (s, c) = deg.to_radians().sin_cos();
    u.scale(c).add(axis.cross(u).scale(s))
}

/// Start after a known collision so a run crossing north is counted once.
/// Retain the actual blocker ending the widest arc.
fn longest(sectors: &[Option<Hit>; 360]) -> (usize, Option<Hit>) {
    let Some(start) = sectors.iter().position(Option::is_some) else {
        return (360, None);
    };
    let (mut run, mut best, mut obstacle) = (0, 0, sectors[start]);
    for i in 1..=360 {
        if let Some(hit) = sectors[(start + i) % 360] {
            if run > best {
                best = run;
                obstacle = Some(hit);
            }
            run = 0;
        } else {
            run += 1;
        }
    }
    (best, obstacle)
}

pub(super) fn fastener(
    world: &Obstacles<'_>,
    socket: Socket,
    driver: DriverSpec,
    r: &mut ErgoReport,
) {
    let Socket {
        name,
        head,
        axis,
        key,
        part,
    } = socket;
    let radius = key.shaft_diameter_mm() * 0.5;
    let start = head.add(axis.scale(0.001));
    let travel = world.travel(start);
    let shaft = driver.shaft_diameter_mm.max(2. * radius) * 0.5;
    // The swept insertion volume extends to free space, even for an obstacle
    // above the handle in its fully seated pose.
    let driver_hit = world
        .frustum(start, axis, travel, [shaft; 2], None)
        .or_else(|| {
            world.frustum(
                head.add(axis.scale(driver.shaft_length_mm)),
                axis,
                travel,
                [driver.handle_diameter_mm * 0.5; 2],
                None,
            )
        });
    let stem = world.frustum(start, axis, travel, [radius; 2], None);
    let bend = head.add(axis.scale(key.short_mm - key.engagement_mm));
    let u = tangent(axis);
    // Each 1° bin covers all intermediate centerlines by bounding the
    // displacement at its far end. Include the rotating end cap too.
    let margin = (key.long_mm + radius) * 0.5_f32.to_radians();
    let mut sectors = [None; 360];
    for (i, sector) in sectors.iter_mut().enumerate() {
        let dir = direction(axis, u, i as f32 + 0.5);
        *sector = world.frustum(
            bend.sub(dir.scale(margin)),
            dir,
            key.long_mm + 2. * margin,
            [radius + margin; 2],
            None,
        );
    }
    let (swing, blocker) = longest(&sectors);
    // Test the endpoints of actual clear bins. For a short sector we
    // separately check whether there is any insertion direction at all.
    let key_hit = stem.or_else(|| {
        let lift = |i: usize| {
            world.arm_lift(
                bend,
                axis,
                direction(axis, u, (i % 360) as f32),
                key.long_mm,
                radius,
            )
        };
        let mut blocked = blocker;
        for i in 0..360 {
            let stroke = if swing >= 60 { 60 } else { 1 };
            if (i..i + stroke).any(|j| sectors[j % 360].is_some()) {
                continue;
            }
            let hit = lift(i).or_else(|| if swing >= 60 { lift(i + 60) } else { None });
            blocked = Some(hit?);
        }
        blocked
    });
    if swing < 60
        && let Some(hit) = blocker
    {
        world.mark(hit, r);
        r.fail(
            DiagnosticCode::WrenchSwing,
            &name,
            "DIN 911 swing obstructed",
            format!("{swing}° against {}", world.name(hit)),
            "≥60° continuous",
        );
    }
    for (hit, title) in [
        (key_hit, "L-key insertion/extraction"),
        (driver_hit, "Driver insertion/extraction"),
    ] {
        if let Some(hit) = hit {
            world.mark(hit, r);
            r.fail(
                DiagnosticCode::ToolAccess,
                &name,
                title,
                format!("blocked by {}", world.name(hit)),
                "clear axial path",
            );
        }
    }
    let risk = if swing < 60 || key_hit.is_some() || driver_hit.is_some() {
        1.
    } else {
        1. - swing as f32 / 360.
    };
    if let Some(id) = part {
        for (v, value) in world.mesh.vertices.iter().zip(&mut r.vertex_risk_01) {
            if v.part_id == id {
                *value = value.max(risk);
            }
        }
    }
    r.fasteners.push(FastenerAccessResult {
        name,
        head_mm: head,
        axis,
        key,
        max_swing_deg: swing as f32,
        swing_obstacle: blocker.map(|h| world.name(h)),
        key_axial_clear: key_hit.is_none(),
        key_obstacle: key_hit.map(|h| world.name(h)),
        driver_clear: driver_hit.is_none(),
        driver_obstacle: driver_hit.map(|h| world.name(h)),
    });
}

pub(super) fn solder(world: &Obstacles<'_>, site: SolderSite, r: &mut ErgoReport) {
    let n = site.normal.normalize();
    let side = site
        .approach_side
        .map(|v| v.sub(n.scale(v.dot(n))))
        .unwrap_or_else(|| tangent(n));
    if !finite(site.position_mm)
        || !finite(site.normal)
        || site.normal.len() < 1e-6
        || !finite(side)
        || side.len() < 1e-6
    {
        r.unknown(&site.name, "invalid iron work plane or approach direction");
        return;
    }
    let u = side.normalize();
    let mut tested = 0;
    let mut clear = 0;
    let mut first = None;
    let mut blocker = None;
    for az in 0..if site.approach_side.is_some() { 1 } else { 72 } {
        let radial = direction(n, u, az as f32 * 5.);
        for tilt in (35..=55).step_by(2) {
            let (s, c) = (tilt as f32).to_radians().sin_cos();
            let dir = n.scale(c).add(radial.scale(s));
            tested += 1;
            if let Some(hit) = world.frustum(site.position_mm, dir, 50., [1., 5.], Some(n)) {
                blocker.get_or_insert(hit);
            } else {
                clear += 1;
                first.get_or_insert(dir);
            }
        }
    }
    let obstacle = if clear == 0 {
        blocker.map(|hit| {
            world.mark(hit, r);
            let name = world.name(hit);
            r.fail(
                DiagnosticCode::ToolAccess,
                &site.name,
                "Soldering iron approach",
                format!("0/{tested} clear, including obstruction by {name}"),
                "one clear 35–55° approach",
            );
            name
        })
    } else {
        None
    };
    r.solder_sites.push(SolderAccessResult {
        site,
        tested_approaches: tested,
        clear_approaches: clear,
        clear_direction: first,
        obstacle,
    });
}
