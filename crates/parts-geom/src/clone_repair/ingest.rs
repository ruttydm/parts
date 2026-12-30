//! Scan I/O and principal-plane estimation. All coordinates are in mm.
use crate::{SceneMesh, Vec2, Vec3};
use std::path::Path;

pub(super) fn vertices(mesh: &SceneMesh) -> Vec<Vec3> {
    let mut pts: Vec<_> = mesh
        .vertices
        .iter()
        .map(|v| Vec3::from_array(v.pos))
        .collect();
    pts.sort_unstable_by(|a, b| {
        a.x.total_cmp(&b.x)
            .then(a.y.total_cmp(&b.y))
            .then(a.z.total_cmp(&b.z))
    });
    pts.dedup();
    pts
}

pub fn read_points(path: &Path) -> Result<Vec<Vec3>, String> {
    let ext = path
        .extension()
        .and_then(|v| v.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let pts = match ext.as_str() {
        "stl" => vertices(&crate::load_external_cad(path)?),
        "ply" => ply(&std::fs::read(path).map_err(|e| e.to_string())?)?,
        "xyz" | "csv" => {
            let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
            let mut out = Vec::new();
            for (i, line) in text.lines().enumerate() {
                let line = line.split('#').next().unwrap_or("").trim();
                if line.is_empty() {
                    continue;
                }
                let fields: Vec<_> = if line.contains(',') {
                    line.split(',').map(str::trim).collect()
                } else {
                    line.split_whitespace().collect()
                };
                if out.is_empty() && fields[0].eq_ignore_ascii_case("x") {
                    continue;
                }
                let field = |k| -> Result<f32, String> {
                    fields
                        .get(k)
                        .and_then(|s: &&str| s.parse().ok())
                        .ok_or_else(|| format!("invalid coordinate on line {}", i + 1))
                };
                out.push(Vec3::new(
                    field(0)?,
                    field(1)?,
                    if fields.len() == 2 { 0.0 } else { field(2)? },
                ));
            }
            out
        }
        _ => return Err("expected .ply, .xyz, .csv or .stl".into()),
    };
    if pts.is_empty() || pts.iter().any(|p| !p.len_sq().is_finite()) {
        return Err("empty or non-finite scan".into());
    }
    Ok(pts)
}

fn binary_number(data: &mut &[u8], ty: &str, little: bool) -> Result<f32, String> {
    macro_rules! read {
        ($t:ty) => {{
            let (field, rest) = data
                .split_at_checked(size_of::<$t>())
                .ok_or("truncated binary PLY")?;
            *data = rest;
            let bytes = field.try_into().unwrap();
            (if little {
                <$t>::from_le_bytes(bytes)
            } else {
                <$t>::from_be_bytes(bytes)
            }) as f32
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

fn ply(mut bytes: &[u8]) -> Result<Vec<Vec3>, String> {
    let mut count = None;
    let mut format = "";
    let mut props = Vec::new();
    let mut vertex = false;
    let mut first = true;
    loop {
        let n = bytes
            .iter()
            .position(|&b| b == b'\n')
            .ok_or("missing PLY end_header")?;
        let line = std::str::from_utf8(&bytes[..n])
            .map_err(|_| "invalid PLY header")?
            .trim();
        bytes = &bytes[n + 1..];
        if first && line != "ply" {
            return Err("invalid PLY magic".into());
        }
        first = false;
        match line.split_whitespace().collect::<Vec<_>>().as_slice() {
            ["format", f, "1.0"] => format = f,
            ["element", "vertex", n] if count.is_none() => {
                count = Some(n.parse::<usize>().map_err(|_| "invalid PLY vertex count")?);
                vertex = true;
            }
            ["element", ..] if count.is_none() => {
                return Err("PLY vertex element must come first".into());
            }
            ["element", ..] => vertex = false,
            ["property", ty, name] if vertex => props.push((*ty, *name)),
            ["property", ..] if vertex => {
                return Err("expected scalar PLY vertex properties".into());
            }
            ["end_header"] => break,
            _ => {}
        }
    }
    let count = count.ok_or("no PLY vertices")?;
    if !["x", "y", "z"]
        .iter()
        .all(|axis| props.iter().any(|(_, name)| name == axis))
    {
        return Err("PLY requires x, y, z".into());
    }
    let ascii = format == "ascii";
    if !ascii && !matches!(format, "binary_little_endian" | "binary_big_endian") {
        return Err("unknown PLY format".into());
    }
    let mut rows = bytes.split(|&v| v == b'\n');
    let mut out = Vec::new();
    for _ in 0..count {
        let mut fields = if ascii {
            std::str::from_utf8(rows.next().ok_or("short PLY")?).map_err(|_| "invalid ASCII PLY")?
        } else {
            ""
        }
        .split_whitespace();
        let mut point = Vec3::ZERO;
        for &(ty, name) in &props {
            let val = if ascii {
                fields
                    .next()
                    .and_then(|s| s.parse().ok())
                    .ok_or("invalid PLY vertex")?
            } else {
                binary_number(&mut bytes, ty, format == "binary_little_endian")?
            };
            match name {
                "x" => point.x = val,
                "y" => point.y = val,
                "z" => point.z = val,
                _ => {}
            }
        }
        out.push(point);
    }
    Ok(out)
}

#[derive(Clone, Debug)]
pub struct AlignedScan {
    /// Projected samples in a right-handed frame with the lower face at Z=0.
    pub points: Vec<Vec2>,
    /// Samples away from both faces, often a cleaner view of bore walls.
    pub wall_points: Vec<Vec2>,
    pub thickness_mm: f32,
    pub x_axis: Vec3,
    pub y_axis: Vec3,
    pub normal: Vec3,
    pub major_axis: Vec2,
    pub base_offset_mm: f32,
}

impl AlignedScan {
    pub(super) fn direction(&self, p: Vec2) -> Vec3 {
        self.x_axis.scale(p.x).add(self.y_axis.scale(p.y))
    }
    pub(super) fn mid_plane(&self, p: Vec2) -> Vec3 {
        self.direction(p).add(
            self.normal
                .scale(self.base_offset_mm + 0.5 * self.thickness_mm),
        )
    }
}

/// Jacobi diagonalization of the symmetric scatter matrix.
fn pca(pts: &[Vec3]) -> [Vec3; 3] {
    let mut mean = [0.; 3];
    for p in pts {
        for (m, x) in mean.iter_mut().zip(p.to_array()) {
            *m += x as f64 / pts.len() as f64;
        }
    }
    let mut a = [[0.0_f64; 3]; 3];
    for p in pts {
        let v = p.to_array();
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += (v[i] as f64 - mean[i]) * (v[j] as f64 - mean[j]);
            }
        }
    }
    let mut axes = [Vec3::X, Vec3::Y, Vec3::Z];
    for _ in 0..12 {
        for (i, j) in [(0, 1), (0, 2), (1, 2)] {
            if a[i][j].abs() < 1e-12 {
                continue;
            }
            let (s, c) = (0.5 * (2. * a[i][j]).atan2(a[i][i] - a[j][j])).sin_cos();
            let rotate = |x: f64, y: f64| (c * x + s * y, c * y - s * x);
            for row in &mut a {
                (row[i], row[j]) = rotate(row[i], row[j]);
            }
            for k in 0..3 {
                (a[i][k], a[j][k]) = rotate(a[i][k], a[j][k]);
            }
            let (x, y) = (axes[i], axes[j]);
            axes[i] = x.scale(c as f32).add(y.scale(s as f32));
            axes[j] = y.scale(c as f32).sub(x.scale(s as f32));
        }
    }
    let mut ids = [0, 1, 2];
    ids.sort_by(|&i, &j| a[j][j].total_cmp(&a[i][i]));
    ids.map(|i| axes[i].normalize())
}

pub fn align_points(pts: &[Vec3], thickness_mm: Option<f32>) -> Result<AlignedScan, String> {
    if pts.len() < 8 || pts.iter().any(|p| !p.len_sq().is_finite()) {
        return Err("#FIT! need at least eight finite scan samples".into());
    }
    let [major, _, mut normal] = pca(pts);
    if normal.z < 0.0 {
        normal = normal.scale(-1.0);
    }
    // Preserve azimuth for flat scans, even when missing teeth turn the PCA axes.
    let reference = if normal.x.abs() < 0.95 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let y_axis = normal.cross(reference).normalize();
    let x_axis = y_axis.cross(normal).normalize();
    let major_axis = Vec2::new(major.dot(x_axis), major.dot(y_axis)).normalize();
    let mut heights: Vec<_> = pts.iter().map(|p| p.dot(normal)).collect();
    heights.sort_unstable_by(f32::total_cmp);
    let trim = pts.len() / 100;
    let mut base_offset_mm = heights[trim];
    let mut top = heights[pts.len() - 1 - trim];
    // Use the medians of dense face bands rather than scan-noise extrema.
    let band = (0.03 * (top - base_offset_mm)).min(0.2);
    let bottom_end = heights.partition_point(|&z| z <= base_offset_mm + band);
    let top_start = heights.partition_point(|&z| z < top - band);
    if bottom_end > pts.len() / 10 && pts.len() - top_start > pts.len() / 10 {
        base_offset_mm = heights[bottom_end / 2];
        top = heights[(top_start + pts.len()) / 2];
    }
    let h = thickness_mm.unwrap_or(top - base_offset_mm);
    if !h.is_finite() || h < 0.001 {
        return Err("#FIT! supply thickness_mm for a planar silhouette".into());
    }
    let mut points: Vec<_> = pts
        .iter()
        .map(|p| Vec2::new(p.dot(x_axis), p.dot(y_axis)))
        .collect();
    points.sort_unstable_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    points.dedup();
    if points.len() < 4 {
        return Err("#FIT! insufficient distinct silhouette points".into());
    }
    let wall_points = pts
        .iter()
        .filter(|p| {
            let t = (p.dot(normal) - base_offset_mm) / h;
            (0.08..0.92).contains(&t)
        })
        .map(|p| Vec2::new(p.dot(x_axis), p.dot(y_axis)))
        .collect();
    Ok(AlignedScan {
        points,
        wall_points,
        thickness_mm: h,
        x_axis,
        y_axis,
        normal,
        major_axis,
        base_offset_mm,
    })
}
