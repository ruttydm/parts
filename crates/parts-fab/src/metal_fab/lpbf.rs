//! Z-up LPBF screening. Signed blade travel is specified as XY azimuth
//! in degrees counterclockwise from +X. Yaw rotates the part about +Z.
pub use super::powder::PowderTrap;
use super::{grid::Grid, powder};
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub enum LpbfAlloy {
    #[default]
    Ti6Al4V,
    Inconel718,
    AlSi10Mg,
    Stainless316L,
}

impl LpbfAlloy {
    pub fn critical_angle_deg(self) -> f64 {
        match self {
            Self::Ti6Al4V => 40.,
            _ => 45.,
        }
    }
    // Linear expansion per kelvin and solid density in g/cm³.
    fn properties(self) -> (f64, f64) {
        match self {
            Self::Ti6Al4V => (8.6e-6, 4.43),
            Self::Inconel718 => (13e-6, 8.19),
            Self::AlSi10Mg => (21e-6, 2.67),
            Self::Stainless316L => (16e-6, 7.99),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LpbfSpec {
    pub alloy: LpbfAlloy,
    pub layer_um: f64,
    pub sweep_deg: f64,
    /// Effective through-wall temperature difference after relaxation, K.
    pub delta_t_k: f64,
    /// Loose powder volume fraction.
    pub packing_fraction: f64,
    /// Optional known unsupported edges, replacing planar mesh inference.
    pub cantilevers: Vec<Cantilever>,
}

impl Default for LpbfSpec {
    fn default() -> Self {
        Self {
            alloy: LpbfAlloy::Ti6Al4V,
            layer_um: 40.,
            sweep_deg: 0.,
            delta_t_k: 180.,
            packing_fraction: 0.55,
            cantilevers: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Cantilever {
    pub tip_mm: Vec3,
    /// Root to free-edge azimuth.
    pub outward_deg: f64,
    /// Inclination from horizontal.
    pub angle_deg: f64,
    pub length_mm: f64,
    pub width_mm: f64,
    pub thickness_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CurlRisk {
    pub edge: Cantilever,
    pub below_critical_angle: bool,
    pub curl_um: f64,
    pub faces_blade: bool,
    pub leading_width_mm: f64,
    pub max_anchor_spacing_mm: f64,
    pub recoater_crash: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LpbfReport {
    pub edges: Vec<CurlRisk>,
    pub yaw_deg: f64,
    pub leading_width_mm: f64,
    pub rotated_leading_width_mm: f64,
    pub traps: Vec<PowderTrap>,
    pub trapped_powder_g: f64,
}

impl LpbfSpec {
    /// Mercelis-Kruth temperature-gradient surrogate. For a linear residual
    /// strain gradient k=alpha*dT/t, a free tip rises by k L²/2.
    pub fn evaluate_edge(&self, edge: Cantilever) -> Result<CurlRisk, &'static str> {
        if !(30.0..=60.).contains(&self.layer_um)
            || !self.sweep_deg.is_finite()
            || !self.delta_t_k.is_finite()
            || self.delta_t_k <= 0.
        {
            return Err(
                "LPBF requires 30–60 µm layers, finite sweep and positive thermal gradient",
            );
        }
        if !edge.tip_mm.to_array().into_iter().all(f32::is_finite)
            || !edge.outward_deg.is_finite()
            || !(0.0..=90.).contains(&edge.angle_deg)
            || ![edge.length_mm, edge.width_mm, edge.thickness_mm]
                .into_iter()
                .all(|v| v > 0. && v.is_finite())
        {
            return Err("invalid LPBF edge");
        }
        let strain = self.alloy.properties().0 * self.delta_t_k;
        let curl_um = 500. * strain * edge.length_mm.powi(2) / edge.thickness_mm;
        let max_anchor_spacing_mm = (self.layer_um * edge.thickness_mm / (500. * strain)).sqrt();
        let projected = width(&edge, self.sweep_deg);
        let faces_blade = projected > 0.;
        if !curl_um.is_finite() || !max_anchor_spacing_mm.is_finite() {
            return Err("LPBF edge exceeds numerical range");
        }
        Ok(CurlRisk {
            edge,
            below_critical_angle: edge.angle_deg < self.alloy.critical_angle_deg(),
            curl_um,
            faces_blade,
            leading_width_mm: projected.abs(),
            max_anchor_spacing_mm,
            recoater_crash: curl_um > self.layer_um && faces_blade,
        })
    }

    pub(super) fn analyze(
        &self,
        mesh: &SceneMesh,
        tree: &MeshBvh,
        grid: &Grid,
        d: &mut [f32],
    ) -> Result<LpbfReport, &'static str> {
        if !(0.0..=1.).contains(&self.packing_fraction)
            || self.packing_fraction == 0.
            || !(30.0..=60.).contains(&self.layer_um)
            || !self.sweep_deg.is_finite()
            || !self.delta_t_k.is_finite()
            || self.delta_t_k <= 0.
        {
            return Err(
                "check LPBF layer height (30–60 µm), thermal gradient, sweep and powder packing",
            );
        }
        let edges = if self.cantilevers.is_empty() {
            infer_edges(mesh, tree, self.alloy.critical_angle_deg())
        } else {
            self.cantilevers.clone()
        };
        let edges = edges
            .into_iter()
            .map(|edge| self.evaluate_edge(edge))
            .collect::<Result<Vec<_>, _>>()?;
        // Width is unsigned here. Merely switching to the other side of a
        // broad edge is less robust than presenting its narrow profile.
        let exposure = |yaw: f64| {
            edges
                .iter()
                .filter(|e| e.curl_um > self.layer_um)
                .map(|e| width(&e.edge, self.sweep_deg - yaw).abs())
                .sum::<f64>()
        };
        let leading_width_mm = exposure(0.);
        let mut rotated_leading_width_mm = leading_width_mm;
        let mut yaw_deg = 0.;
        // The sum of absolute projected widths is concave between successive
        // edge-on orientations. Its minimum is attained at one of these kinks.
        for e in edges.iter().filter(|e| e.curl_um > self.layer_um) {
            let yaw = (self.sweep_deg - e.edge.outward_deg + 90.).rem_euclid(180.);
            let value = exposure(yaw);
            if value < rotated_leading_width_mm {
                yaw_deg = yaw;
                rotated_leading_width_mm = value;
            }
        }
        let traps = powder::audit(
            mesh,
            grid,
            d,
            self.alloy.properties().1 * self.packing_fraction,
        );
        let trapped_powder_g = traps.iter().map(|t| t.mass_g).sum();
        Ok(LpbfReport {
            edges,
            yaw_deg,
            leading_width_mm,
            rotated_leading_width_mm,
            traps,
            trapped_powder_g,
        })
    }
}

// Positive if the free edge faces the oncoming blade.
fn width(e: &Cantilever, sweep: f64) -> f64 {
    let c = -(e.outward_deg - sweep).to_radians().cos();
    if c.abs() < 1e-10 { 0. } else { e.width_mm * c }
}

struct Patch {
    normal: Vec3,
    sample: Vec3,
    points: Vec<Vec3>,
}

// Group adjacent tessellation triangles by CAD face and surface orientation.
// Project along steepest ascent, and probe the opposite skin from a triangle
// interior rather than assuming that a face centroid lies inside its trim.
fn infer_edges(mesh: &SceneMesh, tree: &MeshBvh, critical: f64) -> Vec<Cantilever> {
    let mut patches = BTreeMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v = mesh.vertices[tri[0] as usize];
        let p = tri.map(|i| Vec3::from_array(mesh.vertices[i as usize].pos));
        let n = p[1].sub(p[0]).cross(p[2].sub(p[0])).normalize();
        if n.z >= -1e-4 || p.iter().all(|a| a.z <= tree.bounds().min.z + 1e-4) {
            continue;
        }
        let key = (
            v.part_id,
            v.face_id,
            n.to_array().map(|x| (x * 1000.).round() as i32),
        );
        patches
            .entry(key)
            .or_insert_with(|| Patch {
                normal: n,
                sample: p[0].add(p[1]).add(p[2]).scale(1. / 3.),
                points: Vec::new(),
            })
            .points
            .extend(p);
    }
    let mut out = Vec::new();
    for patch in patches.values() {
        let n = patch.normal;
        let angle_deg = (-n.z as f64).clamp(0., 1.).acos().to_degrees();
        let Some(hit) = tree.ray_cast(patch.sample, n.scale(-1.), 1e-4, f32::INFINITY) else {
            continue;
        };
        if angle_deg >= critical && hit.t > 1.0 {
            continue;
        }
        let mut horizontal = Vec3::new(n.x, n.y, 0.);
        if horizontal.len() < 1e-5 {
            // Flat underside has no uphill direction. Use its short axis
            // as the span and choose the end farther from the build center.
            let mut bounds = parts_geom::Aabb::EMPTY;
            for &p in &patch.points {
                bounds.include_point(p);
            }
            horizontal = if bounds.size().x < bounds.size().y {
                Vec3::X
            } else {
                Vec3::Y
            };
            if bounds.center().sub(tree.bounds().center()).dot(horizontal) < 0. {
                horizontal = horizontal.scale(-1.);
            }
        }
        let across = Vec3::Z.cross(horizontal).normalize();
        let along = n.cross(across).normalize();
        let range = |axis: Vec3| {
            patch
                .points
                .iter()
                .map(|p| p.dot(axis))
                .fold((f32::INFINITY, f32::NEG_INFINITY), |(a, b), x| {
                    (a.min(x), b.max(x))
                })
        };
        let (root, tip) = range(along);
        let (left, right) = range(across);
        if tip <= root || right <= left {
            continue;
        }
        let tip_mm = along
            .scale(tip)
            .add(across.scale((left + right) * 0.5))
            .add(n.scale(n.dot(patch.sample)));
        out.push(Cantilever {
            tip_mm,
            outward_deg: (horizontal.y as f64)
                .atan2(horizontal.x as f64)
                .to_degrees(),
            angle_deg,
            length_mm: (tip - root) as f64,
            width_mm: (right - left) as f64,
            thickness_mm: hit.t as f64,
        });
    }
    out
}
