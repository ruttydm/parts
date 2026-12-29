#![forbid(unsafe_code)]

//! Non-sequential geometric optics for non-overlapping homogeneous solids. Each segment
//! queries the entire BVH. Interfaces split unpolarized power, with no bulk absorption.

use super::{RaySegment, direction, face_path, validate_axis};
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpticalMaterial {
    Air,
    PmmaAcrylic,
    Polycarbonate,
    GlassBk7,
}

impl OpticalMaterial {
    pub fn refractive_index(self) -> f32 {
        match self {
            Self::Air => 1.0,
            Self::PmmaAcrylic => 1.49,
            Self::Polycarbonate => 1.586,
            Self::GlassBk7 => 1.5168,
        }
    }
    fn named(name: &str) -> Option<Self> {
        match name.to_ascii_lowercase().as_str() {
            "pmma" | "acrylic" | "pmma acrylic" => Some(Self::PmmaAcrylic),
            "polycarbonate" | "pc" => Some(Self::Polycarbonate),
            "glass" | "bk7" | "glassbk7" | "n-bk7" => Some(Self::GlassBk7),
            "air" => Some(Self::Air),
            _ => None,
        }
    }
}

/// Full angular aperture in degrees. The LED may start inside the pipe or in air.
/// With no exit face specified, only forward exits from the pipe count.
#[derive(Debug, Clone)]
pub enum OpticalSensorSpec {
    CameraFov {
        origin: Vec3,
        axis: Vec3,
        fov_deg: f32,
        samples: u32,
    },
    LidarCone {
        origin: Vec3,
        axis: Vec3,
        fov_deg: f32,
        samples: u32,
    },
    LedLightPipe {
        origin: Vec3,
        axis: Vec3,
        fov_deg: f32,
        samples: u32,
        pipe_part_id: u32,
        material: OpticalMaterial,
        exit_face: Option<String>,
    },
}

#[derive(Debug, Clone)]
pub struct OpticsRay {
    pub start: Vec3,
    pub end: Vec3,
    pub power: f32,
    pub face_path: Option<String>,
    pub tir: bool,
    pub blocked: bool,
}

#[derive(Debug, Clone)]
pub struct OpticsReport {
    pub occluded_percent: f32,
    pub occluded_solid_angle_sr: f32,
    pub offending_faces: Vec<String>,
    pub transmission_percent: f32,
    pub tir_count: usize,
    pub rays: Vec<OpticsRay>,
    pub diagnostic: Option<&'static str>,
    pub discarded_power_percent: f32,
}

impl OpticsReport {
    pub fn ray_overlay(&self) -> Vec<RaySegment> {
        self.rays
            .iter()
            .map(|r| {
                (
                    r.start.to_array(),
                    r.end.to_array(),
                    if r.blocked {
                        [1., 0.15, 0.2]
                    } else if r.tir {
                        [1., 0.75, 0.12]
                    } else {
                        [0.1, 0.88, 1.]
                    },
                )
            })
            .collect()
    }
}

#[derive(Clone, Copy)]
struct Branch {
    point: Vec3,
    dir: Vec3,
    inside: Option<u32>,
    power: f32,
    depth: u32,
    delivered: bool,
}

/// Return reflected direction, refracted direction (None for TIR), and Fresnel power.
fn interface(d: Vec3, normal: Vec3, n1: f32, n2: f32) -> (Vec3, Option<Vec3>, f32) {
    let n = if d.dot(normal) > 0.0 {
        normal.scale(-1.)
    } else {
        normal
    };
    let ci = (-d.dot(n)).clamp(0., 1.);
    let reflected = d.add(n.scale(2. * ci)).normalize();
    if n1 == n2 {
        return (reflected, Some(d), 0.);
    }
    let eta = n1 / n2;
    let k = 1. - eta * eta * (1. - ci * ci);
    if k <= 0. {
        return (reflected, None, 1.);
    }
    let ct = k.sqrt();
    let rs = (n1 * ci - n2 * ct) / (n1 * ci + n2 * ct);
    let rp = (n2 * ci - n1 * ct) / (n2 * ci + n1 * ct);
    (
        reflected,
        Some(d.scale(eta).add(n.scale(eta * ci - ct)).normalize()),
        (rs * rs + rp * rp) * 0.5,
    )
}

/// Occlusion is the exact blocked fraction of equal-area samples. The continuum estimate
/// converges with sample count. Fresnel ghost branches contribute to LED output, while
/// camera coverage follows the primary transmitted path. Paths are capped for display.
pub fn analyze_optics(mesh: &SceneMesh, spec: &OpticalSensorSpec) -> Result<OpticsReport, String> {
    super::validate_mesh(mesh)?;
    let mut media = BTreeMap::new();
    for part in &mesh.parts {
        if let Some(m) = OpticalMaterial::named(&part.material) {
            media.insert(part.part_id, m);
        }
    }
    let mut pipe = None;
    let mut exit = None;
    let (origin, axis, fov, samples) = match *spec {
        OpticalSensorSpec::CameraFov {
            origin,
            axis,
            fov_deg,
            samples,
        }
        | OpticalSensorSpec::LidarCone {
            origin,
            axis,
            fov_deg,
            samples,
        } => (origin, axis, fov_deg, samples),
        OpticalSensorSpec::LedLightPipe {
            origin,
            axis,
            fov_deg,
            samples,
            pipe_part_id,
            material,
            ref exit_face,
        } => {
            if material == OpticalMaterial::Air || MeshBvh::from_part(mesh, pipe_part_id).is_empty()
            {
                return Err("#REF! missing dielectric light pipe".into());
            }
            if let Some(path) = exit_face
                && mesh
                    .face_by_path(path)
                    .is_none_or(|f| f.part_id != pipe_part_id)
            {
                return Err("#REF! unknown pipe exit face".into());
            }
            pipe = Some(pipe_part_id);
            exit = exit_face.as_deref();
            media.insert(pipe_part_id, material);
            (origin, axis, fov_deg, samples)
        }
    };
    validate_axis(origin, axis)?;
    if !(0.0..=180.).contains(&fov) || !(1..=65536).contains(&samples) {
        return Err("invalid aperture or sample count".into());
    }
    let bvh = MeshBvh::from_scene(mesh);
    let mut initial = None;
    for &id in media.keys() {
        if MeshBvh::from_part(mesh, id).point_inside(origin) && initial.replace(id).is_some() {
            return Err("#APPROX! overlapping optical media".into());
        }
    }
    let range = if bvh.is_empty() {
        100.
    } else {
        (bvh.bounds().radius() * 2.).max(10.)
    };
    let mut rays = vec![];
    let mut faces = BTreeSet::new();
    let (mut blocked, mut tir_count, mut power, mut discarded) = (0, 0, 0.0_f64, 0.0_f64);
    let min_cos = (fov * 0.5).to_radians().cos();
    let axis = axis.normalize();
    let mut stack = vec![];
    for i in 0..samples {
        stack.push(Branch {
            point: origin,
            dir: direction(axis, min_cos, i, samples),
            inside: initial,
            power: 1.,
            depth: 0,
            delivered: false,
        });
        let mut reached = false;
        while let Some(ray) = stack.pop() {
            if ray.depth >= 64 || ray.power < 0.0001 {
                discarded += ray.power as f64;
                continue;
            }
            let hit = bvh.ray_cast(ray.point, ray.dir, 0.0001, f32::INFINITY);
            let mut segment = OpticsRay {
                start: ray.point,
                end: ray.point.add(ray.dir.scale(range)),
                power: ray.power,
                face_path: None,
                tir: false,
                blocked: false,
            };
            if let Some(h) = hit {
                let path = face_path(mesh, h.face_id);
                segment.face_path = Some(path.clone());
                segment.end = h.point;
                if let Some(&m) = media.get(&h.part_id) {
                    let exiting = ray.inside == Some(h.part_id);
                    if !exiting && ray.inside.is_some() {
                        return Err("#APPROX! overlapping optical media".into());
                    }
                    let n = m.refractive_index();
                    let (n1, n2) = if exiting { (n, 1.) } else { (1., n) };
                    let (reflected, refracted, r) =
                        interface(ray.dir, h.normal.normalize(), n1, n2);
                    segment.tir = refracted.is_none();
                    tir_count += usize::from(segment.tir);
                    let next = Branch {
                        point: h.point,
                        depth: ray.depth + 1,
                        ..ray
                    };
                    if (pipe.is_some() || segment.tir) && r > 0. {
                        stack.push(Branch {
                            dir: reflected,
                            power: ray.power * r,
                            ..next
                        });
                    }
                    if let Some(dir) = refracted {
                        let delivered = if pipe == Some(h.part_id) {
                            exiting
                                && exit.map_or_else(
                                    || dir.dot(axis) > 0. && h.normal.dot(axis).abs() > 0.5,
                                    |p| p == path,
                                )
                        } else {
                            ray.delivered
                        };
                        stack.push(Branch {
                            dir,
                            inside: (!exiting).then_some(h.part_id),
                            power: ray.power * (1. - r),
                            delivered,
                            ..next
                        });
                    }
                } else {
                    segment.blocked = true;
                    faces.insert(path);
                }
            } else if ray.inside.is_some() {
                return Err("#SOLID! open optical medium".into());
            } else if pipe.is_none() || ray.delivered {
                reached = true;
                power += ray.power as f64;
            }
            if rays.len() < 16384 {
                rays.push(segment)
            }
        }
        if !reached {
            blocked += 1;
        }
    }
    let fraction = blocked as f32 / samples as f32;
    Ok(OpticsReport {
        occluded_percent: 100. * fraction,
        occluded_solid_angle_sr: fraction * std::f32::consts::TAU * (1. - min_cos),
        offending_faces: faces.into_iter().collect(),
        transmission_percent: (100. * power / samples as f64).min(100.) as f32,
        tir_count,
        rays,
        diagnostic: if pipe.is_none() && blocked > 0 {
            Some("#FOV_CLIP!")
        } else if discarded / samples as f64 > 0.01 {
            Some("#APPROX!")
        } else {
            None
        },
        discarded_power_percent: (100. * discarded / samples as f64) as f32,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn snell_fresnel_and_critical_angle() {
        let n = OpticalMaterial::GlassBk7.refractive_index();
        let (_, _, r) = interface(Vec3::Z, Vec3::Z, 1., n);
        assert!((r - ((n - 1.) / (n + 1.)).powi(2)).abs() < 1e-6);
        let incident = Vec3::new(0.5, 0., 0.75f32.sqrt());
        let (_, refracted, _) = interface(incident, Vec3::Z, 1., n);
        assert!((refracted.unwrap().x - 0.5 / n).abs() < 1e-6);
        let (reflected, refracted, r) = interface(Vec3::new(0.8, 0., 0.6), Vec3::Z, n, 1.);
        assert!(refracted.is_none() && r == 1.);
        assert!((reflected.z + 0.6).abs() < 1e-6);
    }
}
