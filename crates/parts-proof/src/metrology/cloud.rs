//! Coordinates are millimetres. PLY properties are consumed in header order.
#![forbid(unsafe_code)]
use super::RigidTransform;
use crate::SplitMix64;
use parts_geom::{SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PointCloud {
    pub points: Vec<Vec3>,
}

pub fn load_point_cloud(path: impl AsRef<Path>) -> Result<PointCloud, String> {
    let path = path.as_ref();
    let data = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    load_point_cloud_bytes(&data, path.to_str().ok_or("invalid path")?)
}

pub fn load_point_cloud_bytes(
    data: &[u8],
    filename_or_extension: &str,
) -> Result<PointCloud, String> {
    let ext = filename_or_extension
        .rsplit('.')
        .next()
        .unwrap_or_default()
        .to_ascii_lowercase();
    let points = match ext.as_str() {
        "ply" => ply(data)?,
        "xyz" | "csv" => xyz(data)?,
        "stl" => stl(data)?,
        _ => return Err(format!("unsupported scan format: {ext}")),
    };
    if points.is_empty() || points.iter().any(|p| !p.len_sq().is_finite()) {
        return Err("empty or non-finite scan".into());
    }
    Ok(PointCloud { points })
}

fn xyz(data: &[u8]) -> Result<Vec<Vec3>, String> {
    let mut pts = vec![];
    let mut columns = [0, 1, 2];
    let mut first = true;
    for (i, line) in std::str::from_utf8(data)
        .map_err(|_| "invalid scan text")?
        .lines()
        .enumerate()
    {
        let line = line.split('#').next().unwrap().trim();
        if line.is_empty() {
            continue;
        }
        let fields: Vec<_> = if line.contains([',', ';']) {
            line.split([',', ';']).map(str::trim).collect()
        } else {
            line.split_whitespace().collect()
        };
        if first {
            first = false;
            if let [Some(x), Some(y), Some(z)] = ["x", "y", "z"].map(|axis| {
                fields.iter().position(|f| {
                    f.eq_ignore_ascii_case(axis) || f.eq_ignore_ascii_case(&format!("{axis}_mm"))
                })
            }) {
                columns = [x, y, z];
                continue;
            }
        }
        let mut p = [0.; 3];
        for (v, c) in p.iter_mut().zip(columns) {
            *v = fields
                .get(c)
                .and_then(|f| f.parse().ok())
                .ok_or_else(|| format!("invalid XYZ row {}", i + 1))?;
        }
        pts.push(Vec3::from_array(p));
    }
    Ok(pts)
}

fn stl(data: &[u8]) -> Result<Vec<Vec3>, String> {
    let mut pts = vec![];
    if let Some(count) = data.get(80..84)
        && 84 + 50 * u64::from(u32::from_le_bytes(count.try_into().unwrap())) == data.len() as u64
    {
        for facet in data[84..].as_chunks::<50>().0 {
            for vertex in facet[12..48].as_chunks::<12>().0 {
                pts.push(Vec3::from_array([0, 4, 8].map(|i| {
                    f32::from_le_bytes(vertex[i..i + 4].try_into().unwrap())
                })));
            }
        }
    } else {
        let text = std::str::from_utf8(data).map_err(|_| "invalid binary STL length")?;
        if !text.trim_start().starts_with("solid") || !text.contains("endsolid") {
            return Err("invalid STL".into());
        }
        for line in text.lines() {
            let mut fields = line.split_whitespace();
            if fields.next() != Some("vertex") {
                continue;
            }
            let mut p = [0.; 3];
            for v in &mut p {
                *v = fields
                    .next()
                    .and_then(|s| s.parse().ok())
                    .ok_or("invalid STL vertex")?;
            }
            pts.push(Vec3::from_array(p));
        }
        if !pts.len().is_multiple_of(3) {
            return Err("incomplete STL triangle".into());
        }
    }
    Ok(pts)
}

fn scalar(data: &mut &[u8], ty: &str, be: bool) -> Result<f64, String> {
    macro_rules! read {
        ($t:ty) => {{
            let (raw, tail) = data
                .split_at_checked(size_of::<$t>())
                .ok_or("truncated binary PLY")?;
            *data = tail;
            let a = raw.try_into().unwrap();
            f64::from(if be {
                <$t>::from_be_bytes(a)
            } else {
                <$t>::from_le_bytes(a)
            })
        }};
    }
    Ok(match ty {
        "char" | "int8" => read!(i8),
        "uchar" | "uint8" => read!(u8),
        "short" | "int16" => read!(i16),
        "ushort" | "uint16" => read!(u16),
        "int" | "int32" => read!(i32),
        "uint" | "uint32" => read!(u32),
        "float" | "float32" => read!(f32),
        "double" | "float64" => read!(f64),
        _ => return Err(format!("unsupported PLY scalar {ty}")),
    })
}

fn ply(mut data: &[u8]) -> Result<Vec<Vec3>, String> {
    let mut format = "";
    let mut n = None;
    let mut props = vec![];
    let mut vertex = false;
    let mut first = true;
    loop {
        let end = data
            .iter()
            .position(|&b| b == b'\n')
            .ok_or("incomplete PLY header")?;
        let line = std::str::from_utf8(&data[..end])
            .map_err(|_| "invalid PLY header")?
            .trim();
        data = &data[end + 1..];
        if first && line != "ply" {
            return Err("missing PLY magic".into());
        }
        first = false;
        let words: Vec<_> = line.split_whitespace().collect();
        match words.as_slice() {
            ["format", f, "1.0"] => format = *f,
            ["element", "vertex", count] if n.is_none() => {
                n = Some(count.parse::<usize>().map_err(|_| "invalid PLY count")?);
                vertex = true;
            }
            ["element", _, _] if n.is_some() => vertex = false,
            ["property", ty, name] if vertex => props.push((*ty, *name)),
            ["property", ..] if !vertex => (),
            ["comment" | "obj_info", ..] | ["ply"] | [] => (),
            ["end_header"] => break,
            _ => {
                return Err(format!(
                    "invalid PLY header or unsupported layout (expected scalar vertices first): {line}"
                ));
            }
        }
    }
    if !matches!(
        format,
        "ascii" | "binary_big_endian" | "binary_little_endian"
    ) {
        return Err("unsupported PLY format".into());
    }
    let [Some(x), Some(y), Some(z)] =
        ["x", "y", "z"].map(|axis| props.iter().position(|p| p.1 == axis))
    else {
        return Err("missing PLY coordinates".into());
    };
    let mut rows = if format == "ascii" {
        Some(
            std::str::from_utf8(data)
                .map_err(|_| "invalid PLY text")?
                .lines(),
        )
    } else {
        None
    };
    let mut pts = vec![];
    let mut row = vec![0.; props.len()];
    for _ in 0..n.ok_or("missing PLY vertices")? {
        if let Some(lines) = &mut rows {
            let mut fields = lines.next().ok_or("missing PLY row")?.split_whitespace();
            for v in &mut row {
                *v = fields
                    .next()
                    .and_then(|f| f.parse::<f32>().ok())
                    .ok_or("invalid PLY row")?;
            }
        } else {
            for (v, (ty, _)) in row.iter_mut().zip(&props) {
                *v = scalar(&mut data, ty, format == "binary_big_endian")? as f32;
            }
        }
        pts.push(Vec3::new(row[x], row[y], row[z]));
    }
    Ok(pts)
}

/// Sample triangle interiors, excluding bought hardware. Noise is independent per axis.
pub fn sample_synthetic_scan(
    mesh: &SceneMesh,
    transform: RigidTransform,
    scale_xyz: [f32; 3],
    noise_sigma_mm: f32,
    seed: u64,
) -> PointCloud {
    let mut rng = SplitMix64::new(seed);
    let mut points = vec![];
    for idx in mesh.indices.as_chunks::<3>().0 {
        let [a, b, c] = idx.map(|i| mesh.vertices[i as usize]);
        if mesh.face_by_id(a.face_id).is_some_and(|f| f.is_bought) {
            continue;
        }
        let [p, q, r] = [a, b, c].map(|v| Vec3::from_array(v.pos));
        let area = q.sub(p).cross(r.sub(p)).len() * 0.5;
        if area < 1e-8 {
            continue;
        }
        // Interpolate cylindrical patches on the smooth surface. Chord sag
        // on a coarse display mesh would otherwise look like bore shrinkage.
        let [na, nb, nc] = [a, b, c].map(|v| Vec3::from_array(v.normal));
        let curved = mesh
            .face_by_id(a.face_id)
            .is_some_and(|f| matches!(f.kind, parts_geom::SurfaceKind::Cylinder { .. }));
        let signed_radius = [(q.sub(p), nb.sub(na)), (r.sub(p), nc.sub(na))]
            .into_iter()
            .find_map(|(d, dn)| (curved && dn.len_sq() > 1e-6).then(|| d.dot(dn) / dn.len_sq()));
        for _ in 0..(area / 2.).ceil().clamp(2., 256.) as usize {
            let u = rng.next_f64_open01().sqrt() as f32;
            let v = rng.next_f64_open01() as f32;
            let interpolate = |a: Vec3, b: Vec3, c: Vec3| {
                a.scale(1. - u)
                    .add(b.scale(u * (1. - v)))
                    .add(c.scale(u * v))
            };
            let mut point = interpolate(p, q, r);
            if let Some(radius) = signed_radius {
                let n = interpolate(na, nb, nc);
                point = point.add(n.normalize().sub(n).scale(radius));
            }
            let mut pt = point.to_array();
            for (value, scale) in pt.iter_mut().zip(scale_xyz) {
                *value *= scale;
            }
            let mut pt = transform.apply(Vec3::from_array(pt)).to_array();
            for value in &mut pt {
                *value += rng.next_normal() as f32 * noise_sigma_mm;
            }
            points.push(Vec3::from_array(pt));
        }
    }
    PointCloud { points }
}
