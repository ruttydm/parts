use crate::brep::{adaptive_circle_segments, ortho_basis};
use crate::builder::{EdgeKey, PosKey, SceneBuilder, quantize};
use crate::profile2d::{Vec2, triangulate_polygon_with_holes};
use crate::{DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use flate2::Compression;
use flate2::read::DeflateDecoder;
use flate2::write::DeflateEncoder;
use std::collections::{HashMap, VecDeque};
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::fmt::Write as FmtWrite;
use std::fs;
use std::io::{Read, Write};
use std::path::Path;

const IMPORT_PALETTE: [[f32; 3]; 6] = [
    [0.86, 0.50, 0.25],
    [0.30, 0.66, 0.72],
    [0.72, 0.76, 0.82],
    [0.78, 0.64, 0.34],
    [0.54, 0.68, 0.44],
    [0.68, 0.48, 0.68],
];

pub fn load_external_cad(path: &Path) -> Result<SceneMesh, String> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .unwrap_or_default();
    let stem = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("imported")
        .to_string();
    let bytes =
        fs::read(path).map_err(|e| format!("failed to read '{}': {e}", path.display()))?;

    match ext.as_str() {
        "stl" => load_stl_bytes(&bytes, &stem),
        "3mf" => load_3mf_bytes(&bytes, &stem),
        "step" | "stp" => load_step_bytes(&bytes, &stem),
        other => Err(format!(
            "unsupported CAD extension '.{other}' (expected .stl, .3mf, .step, .stp)"
        )),
    }
}

pub fn export_stl(mesh: &SceneMesh, path: &Path) -> Result<(), String> {
    let tri_count = (mesh.indices.len() / 3) as u32;
    let mut buf = Vec::with_capacity(84 + (tri_count as usize) * 50);

    let mut header = [0u8; 80];
    let title = format!("parts binary STL: {}", mesh.name);
    let title_bytes = title.as_bytes();
    let copy_len = title_bytes.len().min(80);
    header[..copy_len].copy_from_slice(&title_bytes[..copy_len]);
    buf.extend_from_slice(&header);
    buf.extend_from_slice(&tri_count.to_le_bytes());

    for tri in mesh.indices.as_chunks::<3>().0 {
        let p0 = Vec3::from_array(mesh.vertices[tri[0] as usize].pos);
        let p1 = Vec3::from_array(mesh.vertices[tri[1] as usize].pos);
        let p2 = Vec3::from_array(mesh.vertices[tri[2] as usize].pos);
        let n = p1.sub(p0).cross(p2.sub(p0)).normalize();
        for v in [n.x, n.y, n.z, p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, p2.x, p2.y, p2.z] {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        buf.extend_from_slice(&0u16.to_le_bytes());
    }

    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| format!("failed to create directory: {e}"))?;
    }
    fs::write(path, &buf).map_err(|e| format!("failed to write STL '{}': {e}", path.display()))
}

pub fn export_3mf(mesh: &SceneMesh, path: &Path) -> Result<(), String> {
    let content_types = r#"<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml" />
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml" />
</Types>
"#;

    let rels = r#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" />
</Relationships>
"#;

    let mut model_xml = String::with_capacity(4096);
    model_xml.push_str(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <metadata name="Application">parts 0.1</metadata>
  <resources>
"#,
    );

    // Group triangles by part_id
    let mut part_tris: HashMap<u32, Vec<[Vec3; 3]>> = HashMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        part_tris.entry(v0.part_id).or_default().push([
            Vec3::from_array(v0.pos),
            Vec3::from_array(v1.pos),
            Vec3::from_array(v2.pos),
        ]);
    }

    let mut built_ids = Vec::new();
    for (idx, part) in mesh.parts.iter().enumerate() {
        let Some(tris) = part_tris.get(&part.part_id) else {
            continue;
        };
        if tris.is_empty() {
            continue;
        }
        let obj_id = idx + 1;
        built_ids.push(obj_id);

        // Deduplicate vertices per object using 1 micron quantization
        let mut vert_map: HashMap<(i64, i64, i64), usize> = HashMap::new();
        let mut verts: Vec<Vec3> = Vec::new();
        let mut indexed_tris: Vec<[usize; 3]> = Vec::with_capacity(tris.len());
        for &[p0, p1, p2] in tris {
            let mut tri_idx = [0usize; 3];
            for (slot, p) in [p0, p1, p2].into_iter().enumerate() {
                let key = quantize(p);
                let vi = *vert_map.entry(key).or_insert_with(|| {
                    let id = verts.len();
                    verts.push(p);
                    id
                });
                tri_idx[slot] = vi;
            }
            if tri_idx[0] != tri_idx[1] && tri_idx[1] != tri_idx[2] && tri_idx[2] != tri_idx[0] {
                indexed_tris.push(tri_idx);
            }
        }

        let safe_name = xml_escape(&part.name);
        let _ = writeln!(
            model_xml,
            "    <object id=\"{obj_id}\" type=\"model\" name=\"{safe_name}\">\n      <mesh>\n        <vertices>"
        );
        for v in &verts {
            let _ = writeln!(
                model_xml,
                "          <vertex x=\"{:.5}\" y=\"{:.5}\" z=\"{:.5}\" />",
                v.x, v.y, v.z
            );
        }
        model_xml.push_str("        </vertices>\n        <triangles>\n");
        for [a, b, c] in &indexed_tris {
            let _ = writeln!(
                model_xml,
                "          <triangle v1=\"{a}\" v2=\"{b}\" v3=\"{c}\" />"
            );
        }
        model_xml.push_str("        </triangles>\n      </mesh>\n    </object>\n");
    }

    model_xml.push_str("  </resources>\n  <build>\n");
    for obj_id in built_ids {
        let _ = writeln!(model_xml, "    <item objectid=\"{obj_id}\" />");
    }
    model_xml.push_str("  </build>\n</model>\n");

    let zip_bytes = write_zip(&[
        ("[Content_Types].xml", content_types.as_bytes()),
        ("_rels/.rels", rels.as_bytes()),
        ("3D/3dmodel.model", model_xml.as_bytes()),
    ])?;

    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| format!("failed to create directory: {e}"))?;
    }
    fs::write(path, &zip_bytes)
        .map_err(|e| format!("failed to write 3MF '{}': {e}", path.display()))
}

pub fn export_step(mesh: &SceneMesh, path: &Path) -> Result<(), String> {
    crate::step_ap214::export_scene_step(mesh, path)
}

// ============================================================================
// STL Loader (Binary + ASCII)
// ============================================================================

fn load_stl_bytes(bytes: &[u8], name: &str) -> Result<SceneMesh, String> {
    if bytes.len() >= 84 {
        let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        let expected = 84usize.saturating_add(count.saturating_mul(50));
        if expected == bytes.len() && count > 0 {
            let mut tris = Vec::with_capacity(count);
            for i in 0..count {
                let off = 84 + i * 50 + 12; // skip 12-byte facet normal
                let read_v = |o: usize| -> Vec3 {
                    let x = f32::from_le_bytes([
                        bytes[o],
                        bytes[o + 1],
                        bytes[o + 2],
                        bytes[o + 3],
                    ]);
                    let y = f32::from_le_bytes([
                        bytes[o + 4],
                        bytes[o + 5],
                        bytes[o + 6],
                        bytes[o + 7],
                    ]);
                    let z = f32::from_le_bytes([
                        bytes[o + 8],
                        bytes[o + 9],
                        bytes[o + 10],
                        bytes[o + 11],
                    ]);
                    Vec3::new(x, y, z)
                };
                tris.push([read_v(off), read_v(off + 12), read_v(off + 24)]);
            }
            return Ok(build_imported_scene(name, vec![(name.to_string(), tris)]));
        }
    }

    // ASCII STL parser
    let text = std::str::from_utf8(bytes)
        .map_err(|_| "invalid STL file: neither valid binary STL nor UTF-8 ASCII STL".to_string())?;
    let mut tris = Vec::new();
    let mut cur = Vec::with_capacity(3);
    for line in text.lines() {
        let t = line.trim();
        if let Some(rest) = t.strip_prefix("vertex") {
            let nums: Vec<f32> = rest
                .split_whitespace()
                .filter_map(|s| s.parse::<f32>().ok())
                .collect();
            if nums.len() >= 3 {
                cur.push(Vec3::new(nums[0], nums[1], nums[2]));
                if cur.len() == 3 {
                    tris.push([cur[0], cur[1], cur[2]]);
                    cur.clear();
                }
            }
        }
    }
    if tris.is_empty() {
        return Err("STL file contained zero triangles".into());
    }
    Ok(build_imported_scene(name, vec![(name.to_string(), tris)]))
}

// ============================================================================
// 3MF Loader (Pure-Rust ZIP + XML)
// ============================================================================

fn load_3mf_bytes(bytes: &[u8], name: &str) -> Result<SceneMesh, String> {
    let entries = read_zip(bytes)?;
    let model_entry = entries
        .iter()
        .find(|(ename, _)| ename.to_ascii_lowercase().ends_with(".model"))
        .ok_or_else(|| "3MF archive does not contain a .model file".to_string())?;
    let xml = std::str::from_utf8(&model_entry.1)
        .map_err(|_| "3MF .model entry is not valid UTF-8".to_string())?;

    // Parse all <object id="..." name="..."> blocks
    let mut objects: HashMap<String, (String, Vec<[Vec3; 3]>)> = HashMap::new();
    let mut obj_order: Vec<String> = Vec::new();
    let mut pos = 0usize;
    while let Some(start_rel) = xml[pos..].find("<object") {
        let start = pos + start_rel;
        let Some(tag_end_rel) = xml[start..].find('>') else {
            break;
        };
        let tag = &xml[start..start + tag_end_rel + 1];
        let obj_id = xml_attr(tag, "id").unwrap_or_else(|| format!("{}", obj_order.len() + 1));
        let obj_name = xml_attr(tag, "name").unwrap_or_else(|| format!("{name}_{obj_id}"));
        let Some(close_rel) = xml[start..].find("</object>") else {
            break;
        };
        let body = &xml[start + tag_end_rel + 1..start + close_rel];
        pos = start + close_rel + "</object>".len();

        let mut verts = Vec::new();
        let mut vpos = 0usize;
        while let Some(vs_rel) = body[vpos..].find("<vertex") {
            let vs = vpos + vs_rel;
            let Some(ve_rel) = body[vs..].find('>') else {
                break;
            };
            let vtag = &body[vs..vs + ve_rel + 1];
            if let (Some(x), Some(y), Some(z)) = (
                xml_attr(vtag, "x").and_then(|s| s.parse::<f32>().ok()),
                xml_attr(vtag, "y").and_then(|s| s.parse::<f32>().ok()),
                xml_attr(vtag, "z").and_then(|s| s.parse::<f32>().ok()),
            ) {
                verts.push(Vec3::new(x, y, z));
            }
            vpos = vs + ve_rel + 1;
        }

        let mut tris = Vec::new();
        let mut tpos = 0usize;
        while let Some(ts_rel) = body[tpos..].find("<triangle") {
            let ts = tpos + ts_rel;
            let Some(te_rel) = body[ts..].find('>') else {
                break;
            };
            let ttag = &body[ts..ts + te_rel + 1];
            if let (Some(v1), Some(v2), Some(v3)) = (
                xml_attr(ttag, "v1").and_then(|s| s.parse::<usize>().ok()),
                xml_attr(ttag, "v2").and_then(|s| s.parse::<usize>().ok()),
                xml_attr(ttag, "v3").and_then(|s| s.parse::<usize>().ok()),
            ) && v1 < verts.len()
                && v2 < verts.len()
                && v3 < verts.len()
            {
                tris.push([verts[v1], verts[v2], verts[v3]]);
            }
            tpos = ts + te_rel + 1;
        }

        if !tris.is_empty() {
            obj_order.push(obj_id.clone());
            objects.insert(obj_id, (obj_name, tris));
        }
    }

    // Check <build><item objectid="..." transform="..."/></build>
    let mut parts: Vec<(String, Vec<[Vec3; 3]>)> = Vec::new();
    if let Some(b_start) = xml.find("<build")
        && let Some(b_end_rel) = xml[b_start..].find("</build>")
    {
        let build_body = &xml[b_start..b_start + b_end_rel];
        let mut ipos = 0usize;
        while let Some(is_rel) = build_body[ipos..].find("<item") {
            let is = ipos + is_rel;
            let Some(ie_rel) = build_body[is..].find('>') else {
                break;
            };
            let itag = &build_body[is..is + ie_rel + 1];
            if let Some(oid) = xml_attr(itag, "objectid")
                && let Some((oname, otris)) = objects.get(&oid)
            {
                let xform = xml_attr(itag, "transform").and_then(|t| parse_3mf_transform(&t));
                let transformed = if let Some(m) = xform {
                    otris
                        .iter()
                        .map(|&[a, b, c]| [apply_3mf(m, a), apply_3mf(m, b), apply_3mf(m, c)])
                        .collect()
                } else {
                    otris.clone()
                };
                parts.push((oname.clone(), transformed));
            }
            ipos = is + ie_rel + 1;
        }
    }

    if parts.is_empty() {
        for oid in obj_order {
            if let Some(entry) = objects.remove(&oid) {
                parts.push(entry);
            }
        }
    }

    if parts.is_empty() {
        return Err("3MF file contained no valid mesh objects".into());
    }
    Ok(build_imported_scene(name, parts))
}

fn parse_3mf_transform(s: &str) -> Option<[f32; 12]> {
    let vals: Vec<f32> = s
        .split_whitespace()
        .filter_map(|t| t.parse::<f32>().ok())
        .collect();
    if vals.len() == 12 {
        let mut m = [0.0f32; 12];
        m.copy_from_slice(&vals);
        Some(m)
    } else {
        None
    }
}

fn apply_3mf(m: [f32; 12], p: Vec3) -> Vec3 {
    // 3MF 4x3 row-vector affine transform: [m00 m01 m02 m10 m11 m12 m20 m21 m22 m30 m31 m32]
    Vec3::new(
        p.x * m[0] + p.y * m[3] + p.z * m[6] + m[9],
        p.x * m[1] + p.y * m[4] + p.z * m[7] + m[10],
        p.x * m[2] + p.y * m[5] + p.z * m[8] + m[11],
    )
}

fn xml_attr(tag: &str, key: &str) -> Option<String> {
    let pat_dq = format!("{key}=\"");
    if let Some(i) = tag.find(&pat_dq) {
        let rest = &tag[i + pat_dq.len()..];
        let end = rest.find('"')?;
        return Some(rest[..end].to_string());
    }
    let pat_sq = format!("{key}='");
    if let Some(i) = tag.find(&pat_sq) {
        let rest = &tag[i + pat_sq.len()..];
        let end = rest.find('\'')?;
        return Some(rest[..end].to_string());
    }
    None
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

// ============================================================================
// ISO-10303-21 STEP Loader
// ============================================================================

type NamedStepFaceGroup = (Option<String>, SurfaceKind, Vec<[Vec3; 3]>);
type NamedStepPart = (String, Vec<NamedStepFaceGroup>);

struct StepEntity {
    kind: String,
    args: String,
}

fn load_step_bytes(bytes: &[u8], name: &str) -> Result<SceneMesh, String> {
    let raw = std::str::from_utf8(bytes)
        .map_err(|_| "STEP file is not valid UTF-8 text".to_string())?;
    let cleaned = strip_step_comments(raw);

    let data_start = cleaned
        .find("DATA;")
        .ok_or_else(|| "STEP file missing DATA; section".to_string())?;
    let data_body = &cleaned[data_start + 5..];
    let data_end = data_body.find("ENDSEC;").unwrap_or(data_body.len());
    let data_sec = &data_body[..data_end];

    let mut entities: HashMap<usize, StepEntity> = HashMap::new();
    for stmt in split_step_statements(data_sec) {
        let s = stmt.trim();
        let Some(rest) = s.strip_prefix('#') else {
            continue;
        };
        let Some(eq_idx) = rest.find('=') else {
            continue;
        };
        let Ok(id) = rest[..eq_idx].trim().parse::<usize>() else {
            continue;
        };
        let rhs = rest[eq_idx + 1..].trim();
        let Some(open_p) = rhs.find('(') else {
            continue;
        };
        let Some(close_p) = rhs.rfind(')') else {
            continue;
        };
        if close_p <= open_p {
            continue;
        }
        let kind = rhs[..open_p].trim().to_ascii_uppercase();
        let args = rhs[open_p + 1..close_p].trim().to_string();
        entities.insert(id, StepEntity { kind, args });
    }

    // 1. Parse CARTESIAN_POINT & DIRECTION
    let mut points: HashMap<usize, Vec3> = HashMap::new();
    let mut dirs: HashMap<usize, Vec3> = HashMap::new();
    for (&id, ent) in &entities {
        if (ent.kind == "CARTESIAN_POINT" || ent.kind == "DIRECTION")
            && let Some(v) = parse_step_vec3(&ent.args)
        {
            if ent.kind == "CARTESIAN_POINT" {
                points.insert(id, v);
            } else {
                dirs.insert(id, v.normalize());
            }
        }
    }

    // 2. Parse AXIS2_PLACEMENT_3D -> (origin, z_axis, x_axis)
    let mut axes: HashMap<usize, (Vec3, Vec3, Vec3)> = HashMap::new();
    for (&id, ent) in &entities {
        if ent.kind == "AXIS2_PLACEMENT_3D" {
            let refs = extract_step_refs(&ent.args);
            if let Some(&loc_id) = refs.first()
                && let Some(&origin) = points.get(&loc_id)
            {
                let z = refs
                    .get(1)
                    .and_then(|r| dirs.get(r))
                    .copied()
                    .unwrap_or(Vec3::Z);
                let ref_x = refs
                    .get(2)
                    .and_then(|r| dirs.get(r))
                    .copied()
                    .unwrap_or_else(|| if z.z.abs() < 0.9 { Vec3::Z } else { Vec3::X });
                let y = z.cross(ref_x).normalize();
                let x = y.cross(z).normalize();
                axes.insert(id, (origin, z, x));
            }
        }
    }

    // 3. Parse VERTEX_POINT, EDGE_CURVE, ORIENTED_EDGE
    let mut vertex_pt: HashMap<usize, Vec3> = HashMap::new();
    for (&id, ent) in &entities {
        if ent.kind == "VERTEX_POINT" {
            let refs = extract_step_refs(&ent.args);
            if let Some(&pid) = refs.first()
                && let Some(&p) = points.get(&pid)
            {
                vertex_pt.insert(id, p);
            }
        }
    }

    // 4. Precompute deterministic per-EDGE_CURVE segment counts (synchronized across paired curved loops)
    let mut ec_segs: HashMap<usize, usize> = HashMap::new();
    for (&ec_id, ec) in &entities {
        if ec.kind != "EDGE_CURVE" {
            continue;
        }
        let ec_refs = extract_step_refs(&ec.args);
        if ec_refs.len() < 3 {
            continue;
        }
        let v_start = ec_refs[0];
        let v_end = ec_refs[1];
        let curve_id = ec_refs[2];
        if let Some(curve) = entities.get(&curve_id)
            && curve.kind == "CIRCLE"
            && let Some(&ax_id) = extract_step_refs(&curve.args).first()
            && let Some(&(c, z_ax, x_ax)) = axes.get(&ax_id)
            && let Some(rad) = parse_last_step_float(&curve.args)
        {
            let sweep = if v_start == v_end {
                TAU
            } else if let (Some(&p0), Some(&p1)) = (vertex_pt.get(&v_start), vertex_pt.get(&v_end))
            {
                let y_ax = z_ax.cross(x_ax).normalize();
                let d0 = p0.sub(c);
                let d1 = p1.sub(c);
                let a0 = d0.dot(y_ax).atan2(d0.dot(x_ax));
                let a1 = d1.dot(y_ax).atan2(d1.dot(x_ax));
                let ec_same = !ec.args.trim_end().ends_with(".F.");
                let mut da = if ec_same { a1 - a0 } else { a0 - a1 };
                while da <= 1e-4 {
                    da += TAU;
                }
                while da > TAU + 1e-4 {
                    da -= TAU;
                }
                da
            } else {
                TAU
            };
            ec_segs.insert(ec_id, adaptive_circle_segments(rad, sweep, 0.05));
        }
    }

    // Synchronize circular edge segment counts on paired loops of Cylinder/Cone/Torus faces
    for _ in 0..32 {
        let mut changed = false;
        for ent in entities.values() {
            if ent.kind != "ADVANCED_FACE" && ent.kind != "FACE_SURFACE" {
                continue;
            }
            let f_refs = extract_step_refs(&ent.args);
            if f_refs.len() < 2 {
                continue;
            }
            let surf_id = *f_refs.last().unwrap();
            let Some(surf) = entities.get(&surf_id) else {
                continue;
            };
            if surf.kind != "CYLINDRICAL_SURFACE"
                && surf.kind != "CONICAL_SURFACE"
                && surf.kind != "TOROIDAL_SURFACE"
            {
                continue;
            }
            let mut circ_ecs = Vec::new();
            for &bid in &f_refs[..f_refs.len() - 1] {
                if let Some(bent) = entities.get(&bid)
                    && let Some(&lid) = extract_step_refs(&bent.args).first()
                    && let Some(lent) = entities.get(&lid)
                    && lent.kind == "EDGE_LOOP"
                {
                    for oe_id in extract_step_refs(&lent.args) {
                        if let Some(oe) = entities.get(&oe_id)
                            && let Some(&ec_id) = extract_step_refs(&oe.args).first()
                            && ec_segs.contains_key(&ec_id)
                        {
                            circ_ecs.push(ec_id);
                        }
                    }
                }
            }
            if circ_ecs.len() >= 2 {
                let mx = circ_ecs
                    .iter()
                    .filter_map(|id| ec_segs.get(id).copied())
                    .max()
                    .unwrap_or(24);
                for id in circ_ecs {
                    if ec_segs.get(&id).copied() != Some(mx) {
                        ec_segs.insert(id, mx);
                        changed = true;
                    }
                }
            }
        }
        if !changed {
            break;
        }
    }

    // Deterministic canonical discretization of an EDGE_CURVE (inclusive endpoints [start..=end])
    let sample_edge_curve = |ec_id: usize, oe_same: bool| -> Option<(Vec<Vec3>, bool)> {
        let ec = entities.get(&ec_id)?;
        let ec_refs = extract_step_refs(&ec.args);
        if ec_refs.len() < 2 {
            return None;
        }
        let ec_same = !ec.args.trim_end().ends_with(".F.");
        let p0 = *vertex_pt.get(&ec_refs[0])?;
        let p1 = *vertex_pt.get(&ec_refs[1])?;
        let is_circle = ec_refs
            .get(2)
            .and_then(|cid| entities.get(cid))
            .is_some_and(|c| c.kind == "CIRCLE");

        let mut pts = if is_circle {
            let curve = entities.get(&ec_refs[2])?;
            let crefs = extract_step_refs(&curve.args);
            let &(c, z_ax, x_ax) = crefs.first().and_then(|aid| axes.get(aid))?;
            let rad = parse_last_step_float(&curve.args)?;
            let y_ax = z_ax.cross(x_ax).normalize();
            let segs = ec_segs.get(&ec_id).copied().unwrap_or(24).max(4);
            let mut out = Vec::with_capacity(segs + 1);
            if ec_refs[0] == ec_refs[1] {
                let d0 = p0.sub(c);
                let a0 = d0.dot(y_ax).atan2(d0.dot(x_ax));
                let sign = if ec_same { 1.0 } else { -1.0 };
                out.push(p0);
                for s in 1..segs {
                    let a = a0 + sign * TAU * (s as f32 / segs as f32);
                    out.push(c.add(x_ax.scale(rad * a.cos())).add(y_ax.scale(rad * a.sin())));
                }
                out.push(p0);
            } else {
                let d0 = p0.sub(c);
                let d1 = p1.sub(c);
                let a0 = d0.dot(y_ax).atan2(d0.dot(x_ax));
                let a1 = d1.dot(y_ax).atan2(d1.dot(x_ax));
                let mut da = if ec_same { a1 - a0 } else { a0 - a1 };
                while da <= 1e-4 {
                    da += TAU;
                }
                while da > TAU + 1e-4 {
                    da -= TAU;
                }
                let sign = if ec_same { 1.0 } else { -1.0 };
                out.push(p0);
                for s in 1..segs {
                    let a = a0 + sign * da * (s as f32 / segs as f32);
                    out.push(c.add(x_ax.scale(rad * a.cos())).add(y_ax.scale(rad * a.sin())));
                }
                out.push(p1);
            }
            out
        } else {
            vec![p0, p1]
        };

        if !oe_same {
            pts.reverse();
        }
        Some((pts, is_circle))
    };

    // Helper to resolve loop (POLY_LOOP or EDGE_LOOP) into cyclic 3D vertices
    let resolve_loop = |loop_id: usize| -> Vec<Vec3> {
        let Some(ent) = entities.get(&loop_id) else {
            return Vec::new();
        };
        if ent.kind == "POLY_LOOP" {
            return extract_step_refs(&ent.args)
                .into_iter()
                .filter_map(|pid| points.get(&pid).copied())
                .collect();
        }
        if ent.kind == "EDGE_LOOP" {
            let mut loop_pts = Vec::new();
            for oe_id in extract_step_refs(&ent.args) {
                let Some(oe) = entities.get(&oe_id) else {
                    continue;
                };
                if oe.kind != "ORIENTED_EDGE" {
                    continue;
                }
                let Some(&ec_id) = extract_step_refs(&oe.args).first() else {
                    continue;
                };
                let oe_same = !oe.args.trim_end().ends_with(".F.");
                if let Some((pts, _)) = sample_edge_curve(ec_id, oe_same)
                    && pts.len() >= 2
                {
                    loop_pts.extend_from_slice(&pts[..pts.len() - 1]);
                }
            }
            return loop_pts;
        }
        Vec::new()
    };

    // Helper to triangulate a single ADVANCED_FACE / FACE_SURFACE (all 5 analytic surfaces!)
    let face_to_tris = |fid: usize| -> (Option<String>, SurfaceKind, Vec<[Vec3; 3]>) {
        let Some(fent) = entities.get(&fid) else {
            return (None, SurfaceKind::Plane, Vec::new());
        };
        if fent.kind != "ADVANCED_FACE" && fent.kind != "FACE_SURFACE" {
            return (None, SurfaceKind::Plane, Vec::new());
        }
        let face_name = extract_step_string(&fent.args).filter(|s| !s.is_empty());
        let f_refs = extract_step_refs(&fent.args);
        if f_refs.is_empty() {
            return (face_name, SurfaceKind::Plane, Vec::new());
        }
        let same_sense = !fent.args.trim_end().ends_with(".F.");
        let surf_id = *f_refs.last().unwrap();
        let surf = entities.get(&surf_id);
        let bound_ids = &f_refs[..f_refs.len().saturating_sub(1)];

        // Extract surface metadata
        let surf_kind = match surf.map(|s| s.kind.as_str()) {
            Some("CYLINDRICAL_SURFACE") => {
                let s = surf.unwrap();
                let rad = parse_last_step_float(&s.args).unwrap_or(1.0);
                let ax = extract_step_refs(&s.args)
                    .first()
                    .and_then(|aid| axes.get(aid))
                    .map(|&(_, z, _)| z)
                    .unwrap_or(Vec3::Z);
                SurfaceKind::Cylinder {
                    radius: rad,
                    axis: ax,
                }
            }
            Some("CONICAL_SURFACE") => SurfaceKind::Cone,
            Some("SPHERICAL_SURFACE") => {
                let rad = parse_last_step_float(&surf.unwrap().args).unwrap_or(1.0);
                SurfaceKind::Sphere { radius: rad }
            }
            Some("TOROIDAL_SURFACE") => {
                let nums = parse_trailing_step_floats(&surf.unwrap().args, 2);
                let ax = extract_step_refs(&surf.unwrap().args)
                    .first()
                    .and_then(|aid| axes.get(aid))
                    .map(|&(_, z, _)| z)
                    .unwrap_or(Vec3::Z);
                SurfaceKind::Torus {
                    major_radius: nums.first().copied().unwrap_or(2.0),
                    minor_radius: nums.get(1).copied().unwrap_or(1.0),
                    axis: ax,
                }
            }
            _ => SurfaceKind::Plane,
        };

        // 1. CYLINDRICAL_SURFACE (full 2-loop OR partial 2-arc strip)
        if let Some(s) = surf
            && s.kind == "CYLINDRICAL_SURFACE"
            && let Some(&ax_id) = extract_step_refs(&s.args).first()
            && let Some(&(c_orig, c_ax, _)) = axes.get(&ax_id)
        {
            let rad_n = |p: Vec3| -> Vec3 {
                let d = p.sub(c_orig);
                let r = d.sub(c_ax.scale(d.dot(c_ax))).normalize();
                if same_sense { r } else { r.scale(-1.0) }
            };
            if bound_ids.len() >= 2 {
                let mut loops = Vec::new();
                for &bid in bound_ids {
                    if let Some(bent) = entities.get(&bid)
                        && let Some(&lid) = extract_step_refs(&bent.args).first()
                    {
                        let pts = resolve_loop(lid);
                        if pts.len() >= 3 {
                            loops.push(pts);
                        }
                    }
                }
                if loops.len() == 2 && loops[0].len() == loops[1].len() {
                    let mut r0 = loops[0].clone();
                    let mut r1 = loops[1].clone();
                    step_align_rings(&mut r0, &mut r1, c_orig, c_ax);
                    let n = r0.len();
                    let mut tris = Vec::with_capacity(n * 2);
                    for i in 0..n {
                        let j = (i + 1) % n;
                        let (a0, a1, b1, b0) = (r0[i], r0[j], r1[j], r1[i]);
                        let exp_n = rad_n(a0).add(rad_n(a1));
                        let tri_n = a1.sub(a0).cross(b1.sub(a0));
                        if tri_n.dot(exp_n) >= 0.0 {
                            tris.push([a0, a1, b1]);
                            tris.push([a0, b1, b0]);
                        } else {
                            tris.push([a0, b1, a1]);
                            tris.push([a0, b0, b1]);
                        }
                    }
                    return (face_name, surf_kind, tris);
                }
            } else if let Some(&bid) = bound_ids.first()
                && let Some(bent) = entities.get(&bid)
                && let Some(&lid) = extract_step_refs(&bent.args).first()
                && let Some(lent) = entities.get(&lid)
                && lent.kind == "EDGE_LOOP"
            {
                let mut arcs = Vec::new();
                for oe_id in extract_step_refs(&lent.args) {
                    if let Some(oe) = entities.get(&oe_id)
                        && let Some(&ec_id) = extract_step_refs(&oe.args).first()
                    {
                        let oe_same = !oe.args.trim_end().ends_with(".F.");
                        if let Some((pts, true)) = sample_edge_curve(ec_id, oe_same) {
                            arcs.push(pts);
                        }
                    }
                }
                if arcs.len() == 2 && arcs[0].len() == arcs[1].len() && arcs[0].len() >= 2 {
                    let a = &arcs[0];
                    let mut b = arcs[1].clone();
                    if a[0].sub(b[0]).len_sq() > a[0].sub(*b.last().unwrap()).len_sq() {
                        b.reverse();
                    }
                    let mut tris = Vec::with_capacity((a.len() - 1) * 2);
                    for i in 0..(a.len() - 1) {
                        let (a0, a1, b1, b0) = (a[i], a[i + 1], b[i + 1], b[i]);
                        let exp_n = rad_n(a0).add(rad_n(a1));
                        let tri_n = a1.sub(a0).cross(b1.sub(a0));
                        if tri_n.dot(exp_n) >= 0.0 {
                            tris.push([a0, a1, b1]);
                            tris.push([a0, b1, b0]);
                        } else {
                            tris.push([a0, b1, a1]);
                            tris.push([a0, b0, b1]);
                        }
                    }
                    return (face_name, surf_kind, tris);
                }
            }
        }

        // 2. CONICAL_SURFACE (2-loop frustum, 1-loop pointed cone, or partial cone sweep)
        if let Some(s) = surf
            && s.kind == "CONICAL_SURFACE"
            && let Some(&ax_id) = extract_step_refs(&s.args).first()
            && let Some(&(c_orig, c_ax, _)) = axes.get(&ax_id)
        {
            let nums = parse_trailing_step_floats(&s.args, 2);
            let r_ref = nums.first().copied().unwrap_or(0.0);
            let semi = nums.get(1).copied().unwrap_or(0.5);
            let cone_n = |p: Vec3| -> Vec3 {
                let d = p.sub(c_orig);
                let r = d.sub(c_ax.scale(d.dot(c_ax))).normalize();
                let raw = r.scale(semi.cos()).sub(c_ax.scale(semi.sin())).normalize();
                if same_sense { raw } else { raw.scale(-1.0) }
            };
            let apex = c_orig.sub(c_ax.scale(r_ref / semi.tan().max(1e-5)));

            if bound_ids.len() >= 2 {
                let mut loops = Vec::new();
                for &bid in bound_ids {
                    if let Some(bent) = entities.get(&bid)
                        && let Some(&lid) = extract_step_refs(&bent.args).first()
                    {
                        let pts = resolve_loop(lid);
                        if pts.len() >= 3 {
                            loops.push(pts);
                        }
                    }
                }
                if loops.len() == 2 && loops[0].len() == loops[1].len() {
                    let mut r0 = loops[0].clone();
                    let mut r1 = loops[1].clone();
                    step_align_rings(&mut r0, &mut r1, c_orig, c_ax);
                    let n = r0.len();
                    let mut tris = Vec::with_capacity(n * 2);
                    for i in 0..n {
                        let j = (i + 1) % n;
                        let (a0, a1, b1, b0) = (r0[i], r0[j], r1[j], r1[i]);
                        let exp_n = cone_n(a0).add(cone_n(a1));
                        let tri_n = a1.sub(a0).cross(b1.sub(a0));
                        if tri_n.dot(exp_n) >= 0.0 {
                            tris.push([a0, a1, b1]);
                            tris.push([a0, b1, b0]);
                        } else {
                            tris.push([a0, b1, a1]);
                            tris.push([a0, b0, b1]);
                        }
                    }
                    return (face_name, surf_kind, tris);
                }
            } else if let Some(&bid) = bound_ids.first()
                && let Some(bent) = entities.get(&bid)
                && let Some(&lid) = extract_step_refs(&bent.args).first()
                && let Some(lent) = entities.get(&lid)
                && lent.kind == "EDGE_LOOP"
            {
                let oes = extract_step_refs(&lent.args);
                if oes.len() == 1 {
                    // Full pointed cone
                    let ring = resolve_loop(lid);
                    let n = ring.len();
                    let mut tris = Vec::with_capacity(n);
                    for i in 0..n {
                        let j = (i + 1) % n;
                        let (a0, a1) = (ring[i], ring[j]);
                        let exp_n = cone_n(a0).add(cone_n(a1));
                        let tri_n = a1.sub(a0).cross(apex.sub(a0));
                        if tri_n.dot(exp_n) >= 0.0 {
                            tris.push([a0, a1, apex]);
                        } else {
                            tris.push([a0, apex, a1]);
                        }
                    }
                    return (face_name, surf_kind, tris);
                } else {
                    let mut arcs = Vec::new();
                    for oe_id in oes {
                        if let Some(oe) = entities.get(&oe_id)
                            && let Some(&ec_id) = extract_step_refs(&oe.args).first()
                        {
                            let oe_same = !oe.args.trim_end().ends_with(".F.");
                            if let Some((pts, true)) = sample_edge_curve(ec_id, oe_same) {
                                arcs.push(pts);
                            }
                        }
                    }
                    if arcs.len() == 2 && arcs[0].len() == arcs[1].len() && arcs[0].len() >= 2 {
                        let a = &arcs[0];
                        let mut b = arcs[1].clone();
                        if a[0].sub(b[0]).len_sq() > a[0].sub(*b.last().unwrap()).len_sq() {
                            b.reverse();
                        }
                        let mut tris = Vec::with_capacity((a.len() - 1) * 2);
                        for i in 0..(a.len() - 1) {
                            let (a0, a1, b1, b0) = (a[i], a[i + 1], b[i + 1], b[i]);
                            let exp_n = cone_n(a0).add(cone_n(a1));
                            let tri_n = a1.sub(a0).cross(b1.sub(a0));
                            if tri_n.dot(exp_n) >= 0.0 {
                                tris.push([a0, a1, b1]);
                                tris.push([a0, b1, b0]);
                            } else {
                                tris.push([a0, b1, a1]);
                                tris.push([a0, b0, b1]);
                            }
                        }
                        return (face_name, surf_kind, tris);
                    } else if arcs.len() == 1 && arcs[0].len() >= 2 {
                        let a = &arcs[0];
                        let mut tris = Vec::with_capacity(a.len() - 1);
                        for i in 0..(a.len() - 1) {
                            let (a0, a1) = (a[i], a[i + 1]);
                            let exp_n = cone_n(a0).add(cone_n(a1));
                            let tri_n = a1.sub(a0).cross(apex.sub(a0));
                            if tri_n.dot(exp_n) >= 0.0 {
                                tris.push([a0, a1, apex]);
                            } else {
                                tris.push([a0, apex, a1]);
                            }
                        }
                        return (face_name, surf_kind, tris);
                    }
                }
            }
        }

        // 3. SPHERICAL_SURFACE (hemisphere bounded by equatorial circle)
        if let Some(s) = surf
            && s.kind == "SPHERICAL_SURFACE"
            && let Some(&ax_id) = extract_step_refs(&s.args).first()
            && let Some(&(center, _, _)) = axes.get(&ax_id)
            && let Some(radius) = parse_last_step_float(&s.args)
            && let Some(&bid) = bound_ids.first()
            && let Some(bent) = entities.get(&bid)
            && let Some(&lid) = extract_step_refs(&bent.args).first()
        {
            let eq = resolve_loop(lid);
            let n_lon = eq.len();
            if n_lon >= 3 {
                // Orientation of equatorial ring determines hemisphere pole direction!
                let v0 = eq[0].sub(center);
                let v1 = eq[1].sub(center);
                let pole_dir = v0.cross(v1).normalize();
                let pole = center.add(pole_dir.scale(radius));
                let n_lat = (n_lon / 4).clamp(4, 24);
                let mut rings: Vec<Vec<Vec3>> = Vec::with_capacity(n_lat);
                rings.push(eq);
                for lat in 1..n_lat {
                    let phi = FRAC_PI_2 * (lat as f32 / n_lat as f32);
                    let (sp, cp) = phi.sin_cos();
                    let r = rings[0]
                        .iter()
                        .map(|&ep| {
                            let rd = ep.sub(center).normalize();
                            center
                                .add(rd.scale(radius * cp))
                                .add(pole_dir.scale(radius * sp))
                        })
                        .collect();
                    rings.push(r);
                }
                let mut tris = Vec::with_capacity(n_lon * n_lat * 2);
                for lat in 0..(n_lat - 1) {
                    for i in 0..n_lon {
                        let j = (i + 1) % n_lon;
                        let (p00, p01, p11, p10) = (
                            rings[lat][i],
                            rings[lat][j],
                            rings[lat + 1][j],
                            rings[lat + 1][i],
                        );
                        let exp = p00.sub(center);
                        if p01.sub(p00).cross(p11.sub(p00)).dot(exp) >= 0.0 {
                            tris.push([p00, p01, p11]);
                            tris.push([p00, p11, p10]);
                        } else {
                            tris.push([p00, p11, p01]);
                            tris.push([p00, p10, p11]);
                        }
                    }
                }
                let top_r = rings.last().unwrap();
                for i in 0..n_lon {
                    let j = (i + 1) % n_lon;
                    let (p0, p1) = (top_r[i], top_r[j]);
                    if p1.sub(p0).cross(pole.sub(p0)).dot(pole_dir) >= 0.0 {
                        tris.push([p0, p1, pole]);
                    } else {
                        tris.push([p0, pole, p1]);
                    }
                }
                return (face_name, surf_kind, tris);
            }
        }

        // 4. TOROIDAL_SURFACE (upper / lower half-shell bounded by outer & inner equator circles)
        if let Some(s) = surf
            && s.kind == "TOROIDAL_SURFACE"
            && let Some(&ax_id) = extract_step_refs(&s.args).first()
            && let Some(&(center, t_ax, _)) = axes.get(&ax_id)
            && bound_ids.len() >= 2
        {
            let nums = parse_trailing_step_floats(&s.args, 2);
            let major_r = nums.first().copied().unwrap_or(2.0);
            let minor_r = nums.get(1).copied().unwrap_or(1.0);
            let mut rings = Vec::new();
            for &bid in bound_ids {
                if let Some(bent) = entities.get(&bid)
                    && let Some(&lid) = extract_step_refs(&bent.args).first()
                {
                    let pts = resolve_loop(lid);
                    if pts.len() >= 3 {
                        rings.push(pts);
                    }
                }
            }
            if rings.len() == 2 && rings[0].len() == rings[1].len() {
                let rad0 = rings[0][0].sub(center).len();
                let (mut outer_r, mut inner_r) = if rad0 > major_r {
                    (rings[0].clone(), rings[1].clone())
                } else {
                    (rings[1].clone(), rings[0].clone())
                };
                // Outer ring winding around t_ax distinguishes upper (+t_ax) vs lower (-t_ax) half
                let w = outer_r[0]
                    .sub(center)
                    .cross(outer_r[1].sub(center))
                    .dot(t_ax);
                let sign = if w >= 0.0 { 1.0f32 } else { -1.0f32 };
                step_align_rings(&mut outer_r, &mut inner_r, center, t_ax);
                let n_maj = outer_r.len();
                let n_min = (n_maj / 2).clamp(8, 32);
                let mut rows: Vec<Vec<(Vec3, Vec3)>> = Vec::with_capacity(n_min + 1);
                for k in 0..=n_min {
                    let phi = PI * (k as f32 / n_min as f32);
                    let cp = phi.cos();
                    let sp = sign * phi.sin();
                    let mut row = Vec::with_capacity(n_maj);
                    for i in 0..n_maj {
                        let d = outer_r[i].sub(center);
                        let rd = d.sub(t_ax.scale(d.dot(t_ax))).normalize();
                        let nrm = rd.scale(cp).add(t_ax.scale(sp)).normalize();
                        let pos = if k == 0 {
                            outer_r[i]
                        } else if k == n_min {
                            inner_r[i]
                        } else {
                            center
                                .add(rd.scale(major_r + minor_r * cp))
                                .add(t_ax.scale(minor_r * sp))
                        };
                        row.push((pos, nrm));
                    }
                    rows.push(row);
                }
                let mut tris = Vec::with_capacity(n_maj * n_min * 2);
                for k in 0..n_min {
                    for i in 0..n_maj {
                        let j = (i + 1) % n_maj;
                        let (p00, n00) = rows[k][i];
                        let (p01, _) = rows[k][j];
                        let (p11, n11) = rows[k + 1][j];
                        let (p10, _) = rows[k + 1][i];
                        if p01.sub(p00).cross(p11.sub(p00)).dot(n00.add(n11)) >= 0.0 {
                            tris.push([p00, p01, p11]);
                            tris.push([p00, p11, p10]);
                        } else {
                            tris.push([p00, p11, p01]);
                            tris.push([p00, p10, p11]);
                        }
                    }
                }
                return (face_name, surf_kind, tris);
            }
        }

        // 5. PLANE (with arbitrary FACE_OUTER_BOUND + 0..N FACE_BOUND holes via hole-bridging triangulation!)
        let mut outer_3d: Option<Vec<Vec3>> = None;
        let mut holes_3d: Vec<Vec<Vec3>> = Vec::new();
        for &bid in bound_ids {
            let Some(bent) = entities.get(&bid) else {
                continue;
            };
            if bent.kind != "FACE_OUTER_BOUND" && bent.kind != "FACE_BOUND" {
                continue;
            }
            let Some(&lid) = extract_step_refs(&bent.args).first() else {
                continue;
            };
            let pts = resolve_loop(lid);
            if pts.len() < 3 {
                continue;
            }
            if bent.kind == "FACE_OUTER_BOUND" && outer_3d.is_none() {
                outer_3d = Some(pts);
            } else {
                holes_3d.push(pts);
            }
        }

        let Some(outer_pts) = outer_3d.or_else(|| {
            if holes_3d.is_empty() {
                None
            } else {
                Some(holes_3d.remove(0))
            }
        }) else {
            return (face_name, surf_kind, Vec::new());
        };

        let (origin, n_exp, u_ax) = if let Some(s) = surf
            && s.kind == "PLANE"
            && let Some(&ax_id) = extract_step_refs(&s.args).first()
            && let Some(&(o, z, x)) = axes.get(&ax_id)
        {
            let n = if same_sense { z } else { z.scale(-1.0) };
            (o, n.normalize(), x.normalize())
        } else {
            let n = outer_pts[1]
                .sub(outer_pts[0])
                .cross(outer_pts[2].sub(outer_pts[0]))
                .normalize();
            let (u, _) = ortho_basis(n);
            (outer_pts[0], n, u)
        };
        let u = u_ax.sub(n_exp.scale(u_ax.dot(n_exp))).normalize();
        let v = n_exp.cross(u).normalize();
        let to_2d = |p: Vec3| -> Vec2 {
            let d = p.sub(origin);
            Vec2::new(d.dot(u), d.dot(v))
        };
        let q2 = |q: Vec2| -> (i64, i64) {
            (
                (q.x as f64 * 100_000.0).round() as i64,
                (q.y as f64 * 100_000.0).round() as i64,
            )
        };
        let mut lookup: HashMap<(i64, i64), Vec3> = HashMap::new();
        let outer_2d: Vec<Vec2> = outer_pts
            .iter()
            .map(|&p| {
                let q = to_2d(p);
                lookup.entry(q2(q)).or_insert(p);
                q
            })
            .collect();
        let holes_2d: Vec<Vec<Vec2>> = holes_3d
            .iter()
            .map(|h| {
                h.iter()
                    .map(|&p| {
                        let q = to_2d(p);
                        lookup.entry(q2(q)).or_insert(p);
                        q
                    })
                    .collect()
            })
            .collect();

        let tris_2d = triangulate_polygon_with_holes(&outer_2d, &holes_2d);
        let mut tris = Vec::with_capacity(tris_2d.len());
        for [a, b, c] in tris_2d {
            let p0 = lookup
                .get(&q2(a))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(a.x)).add(v.scale(a.y)));
            let p1 = lookup
                .get(&q2(b))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(b.x)).add(v.scale(b.y)));
            let p2 = lookup
                .get(&q2(c))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(c.x)).add(v.scale(c.y)));
            if p1.sub(p0).cross(p2.sub(p0)).dot(n_exp) >= 0.0 {
                tris.push([p0, p1, p2]);
            } else {
                tris.push([p0, p2, p1]);
            }
        }
        (face_name, surf_kind, tris)
    };

    // Group faces by MANIFOLD_SOLID_BREP / FACETED_BREP / CLOSED_SHELL
    let mut parts_named: Vec<NamedStepPart> = Vec::new();
    let mut brep_entries: Vec<(usize, String, usize)> = Vec::new();
    for (&id, ent) in &entities {
        if ent.kind == "MANIFOLD_SOLID_BREP" || ent.kind == "FACETED_BREP" {
            let refs = extract_step_refs(&ent.args);
            if let Some(&shell_id) = refs.first() {
                let pname = extract_step_string(&ent.args)
                    .filter(|s| !s.is_empty())
                    .unwrap_or_else(|| format!("{name}_{id}"));
                brep_entries.push((id, pname, shell_id));
            }
        }
    }
    brep_entries.sort_by_key(|(id, _, _)| *id);

    for (_, pname, shell_id) in brep_entries {
        let Some(shell) = entities.get(&shell_id) else {
            continue;
        };
        let mut fgroups = Vec::new();
        for fid in extract_step_refs(&shell.args) {
            let (fnm, sk, tris) = face_to_tris(fid);
            if !tris.is_empty() {
                fgroups.push((fnm, sk, tris));
            }
        }
        if !fgroups.is_empty() {
            parts_named.push((pname, fgroups));
        }
    }

    // Fallback: collect all ADVANCED_FACE / FACE_SURFACE directly
    if parts_named.is_empty() {
        let mut fids: Vec<usize> = entities
            .iter()
            .filter(|(_, e)| e.kind == "ADVANCED_FACE" || e.kind == "FACE_SURFACE")
            .map(|(&id, _)| id)
            .collect();
        fids.sort_unstable();
        let mut fgroups = Vec::new();
        for fid in fids {
            let (fnm, sk, tris) = face_to_tris(fid);
            if !tris.is_empty() {
                fgroups.push((fnm, sk, tris));
            }
        }
        if !fgroups.is_empty() {
            parts_named.push((name.to_string(), fgroups));
        }
    }

    // Second fallback: triangulate standalone POLY_LOOP entities if no ADVANCED_FACE
    if parts_named.is_empty() {
        let mut tris = Vec::new();
        let mut lids: Vec<usize> = entities
            .iter()
            .filter(|(_, e)| e.kind == "POLY_LOOP")
            .map(|(&id, _)| id)
            .collect();
        lids.sort_unstable();
        for lid in lids {
            let pts = resolve_loop(lid);
            if pts.len() >= 3 {
                for k in 1..(pts.len() - 1) {
                    tris.push([pts[0], pts[k], pts[k + 1]]);
                }
            }
        }
        if !tris.is_empty() {
            parts_named.push((name.to_string(), vec![(None, SurfaceKind::Plane, tris)]));
        }
    }

    if parts_named.is_empty() {
        return Err("STEP file contained no readable faceted or analytic faces".into());
    }

    // If the STEP file carries named semantic faces (e.g. from `export_brep_step`), preserve them!
    let has_named = parts_named
        .iter()
        .any(|(_, fg)| fg.iter().any(|(n, _, _)| n.is_some()));
    if has_named {
        Ok(build_named_step_scene(name, parts_named))
    } else {
        let flat: Vec<(String, Vec<[Vec3; 3]>)> = parts_named
            .into_iter()
            .map(|(pname, fg)| {
                let tris = fg.into_iter().flat_map(|(_, _, t)| t).collect();
                (pname, tris)
            })
            .collect();
        Ok(build_imported_scene(name, flat))
    }
}

fn step_align_rings(r0: &mut [Vec3], r1: &mut [Vec3], origin: Vec3, axis: Vec3) {
    let n = r0.len();
    if n < 3 || r1.len() != n {
        return;
    }
    let (u, v) = ortho_basis(axis);
    let ang = |p: Vec3| -> f32 {
        let d = p.sub(origin);
        d.dot(v).atan2(d.dot(u))
    };
    let step = |ring: &[Vec3]| -> f32 {
        let mut da = ang(ring[1]) - ang(ring[0]);
        while da > PI {
            da -= TAU;
        }
        while da < -PI {
            da += TAU;
        }
        da
    };
    if step(r0) * step(r1) < 0.0 {
        r1.reverse();
    }
    let a0 = ang(r0[0]);
    let mut best_shift = 0usize;
    let mut best_err = f32::INFINITY;
    for (idx, &p) in r1.iter().enumerate() {
        let mut da = (ang(p) - a0).abs();
        if da > PI {
            da = TAU - da;
        }
        if da < best_err {
            best_err = da;
            best_shift = idx;
        }
    }
    r1.rotate_left(best_shift);
}

fn parse_trailing_step_floats(args: &str, count: usize) -> Vec<f32> {
    let mut out = Vec::with_capacity(count);
    for tok in args.rsplit(',') {
        if let Ok(v) = tok.trim().parse::<f32>() {
            out.push(v);
            if out.len() == count {
                break;
            }
        }
    }
    out.reverse();
    out
}

fn build_named_step_scene(name: &str, parts: Vec<NamedStepPart>) -> SceneMesh {
    let mut scene = SceneBuilder::new(name);
    let smooth_cos = 28.0_f32.to_radians().cos();

    for (idx, (part_name, face_groups)) in parts.into_iter().enumerate() {
        let color = IMPORT_PALETTE[idx % IMPORT_PALETTE.len()];
        let mut pb = scene.start_part(
            part_name.clone(),
            part_name.clone(),
            "STEP B-Rep",
            PartKind::Printed,
            color,
            Vec3::new(0.0, 0.0, (idx as f32) * 18.0),
            1.27,
        );

        // Merge triangles sharing identical semantic face path (e.g. faceted export_step)
        let mut merged_order: Vec<String> = Vec::new();
        let mut merged_map: HashMap<String, (SurfaceKind, Vec<[Vec3; 3]>)> = HashMap::new();
        let mut anon_counter = 0usize;
        for (opt_name, sk, tris) in face_groups {
            let fpath = opt_name.unwrap_or_else(|| {
                anon_counter += 1;
                format!("{part_name}.face_{anon_counter}")
            });
            let entry = merged_map.entry(fpath.clone()).or_insert_with(|| {
                merged_order.push(fpath);
                (sk, Vec::new())
            });
            entry.1.extend(tris);
        }

        // Build per-vertex normal smoothing index across the part
        let mut all_tris: Vec<(u32, [Vec3; 3], Vec3)> = Vec::new();
        let mut vert_tris: HashMap<PosKey, Vec<usize>> = HashMap::new();
        for fpath in merged_order {
            let (sk, tris) = merged_map.remove(&fpath).unwrap();
            let fid = pb.add_face(fpath, sk, color, None, DiffTag::Unchanged);
            for [p0, p1, p2] in tris {
                let n = p1.sub(p0).cross(p2.sub(p0)).normalize();
                let ti = all_tris.len();
                all_tris.push((fid, [p0, p1, p2], n));
                vert_tris.entry(quantize(p0)).or_default().push(ti);
                vert_tris.entry(quantize(p1)).or_default().push(ti);
                vert_tris.entry(quantize(p2)).or_default().push(ti);
            }
        }

        for &(fid, [p0, p1, p2], nt) in &all_tris {
            let smooth_n = |p: Vec3| -> Vec3 {
                let mut acc = Vec3::ZERO;
                if let Some(list) = vert_tris.get(&quantize(p)) {
                    for &oti in list {
                        let on = all_tris[oti].2;
                        if nt.dot(on) >= smooth_cos {
                            acc = acc.add(on);
                        }
                    }
                }
                if acc.len_sq() > 1e-6 {
                    acc.normalize()
                } else {
                    nt
                }
            };
            pb.push_tri(fid, p0, p1, p2, smooth_n(p0), smooth_n(p1), smooth_n(p2));
        }

        pb.finish(&mut scene);
    }

    scene.finish()
}

fn strip_step_comments(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0;
    let mut in_str = false;
    while i < bytes.len() {
        if !in_str && i + 1 < bytes.len() && bytes[i] == b'/' && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            i = (i + 2).min(bytes.len());
            continue;
        }
        if bytes[i] == b'\'' {
            in_str = !in_str;
        }
        out.push(bytes[i] as char);
        i += 1;
    }
    out
}

fn split_step_statements(data: &str) -> Vec<String> {
    let mut stmts = Vec::new();
    let mut cur = String::new();
    let mut in_str = false;
    for ch in data.chars() {
        if ch == '\'' {
            in_str = !in_str;
        }
        if ch == ';' && !in_str {
            if !cur.trim().is_empty() {
                stmts.push(std::mem::take(&mut cur));
            } else {
                cur.clear();
            }
        } else if ch != '\r' && ch != '\n' {
            cur.push(ch);
        }
    }
    stmts
}

fn extract_step_refs(args: &str) -> Vec<usize> {
    let mut refs = Vec::new();
    let bytes = args.as_bytes();
    let mut i = 0;
    let mut in_str = false;
    while i < bytes.len() {
        if bytes[i] == b'\'' {
            in_str = !in_str;
            i += 1;
            continue;
        }
        if !in_str && bytes[i] == b'#' {
            i += 1;
            let start = i;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
            if i > start
                && let Ok(id) = args[start..i].parse::<usize>()
            {
                refs.push(id);
            }
            continue;
        }
        i += 1;
    }
    refs
}

fn extract_step_string(args: &str) -> Option<String> {
    let start = args.find('\'')?;
    let rest = &args[start + 1..];
    let end = rest.find('\'')?;
    Some(rest[..end].to_string())
}

fn parse_step_vec3(args: &str) -> Option<Vec3> {
    let open = args.rfind('(')?;
    let close = args[open..].find(')')?;
    let inner = &args[open + 1..open + close];
    let nums: Vec<f32> = inner
        .split(',')
        .filter_map(|t| t.trim().parse::<f32>().ok())
        .collect();
    if nums.len() >= 3 {
        Some(Vec3::new(nums[0], nums[1], nums[2]))
    } else {
        None
    }
}

fn parse_last_step_float(args: &str) -> Option<f32> {
    args.rsplit(',')
        .next()
        .and_then(|t| t.trim().parse::<f32>().ok())
}

// ============================================================================
// Common Imported Mesh -> SceneMesh Builder (Smooth Normals + Face Grouping)
// ============================================================================

fn build_imported_scene(name: &str, raw_parts: Vec<(String, Vec<[Vec3; 3]>)>) -> SceneMesh {
    let mut scene = SceneBuilder::new(name);
    let smooth_cos = 28.0_f32.to_radians().cos();
    let group_cos = 18.0_f32.to_radians().cos();

    for (idx, (part_name, tris)) in raw_parts.into_iter().enumerate() {
        let color = IMPORT_PALETTE[idx % IMPORT_PALETTE.len()];
        let mut pb = scene.start_part(
            part_name.clone(),
            part_name.clone(),
            "Imported",
            PartKind::Printed,
            color,
            Vec3::new(0.0, 0.0, (idx as f32) * 18.0),
            1.27,
        );

        // Compute per-triangle geometric normals & quantized vertices
        let mut tri_normals = Vec::with_capacity(tris.len());
        let mut tri_keys = Vec::with_capacity(tris.len());
        let mut vert_tris: HashMap<PosKey, Vec<usize>> = HashMap::new();
        let mut edge_tris: HashMap<EdgeKey, Vec<usize>> = HashMap::new();

        for (ti, &[p0, p1, p2]) in tris.iter().enumerate() {
            let n = p1.sub(p0).cross(p2.sub(p0)).normalize();
            let k0 = quantize(p0);
            let k1 = quantize(p1);
            let k2 = quantize(p2);
            tri_normals.push(n);
            tri_keys.push([k0, k1, k2]);
            vert_tris.entry(k0).or_default().push(ti);
            vert_tris.entry(k1).or_default().push(ti);
            vert_tris.entry(k2).or_default().push(ti);
            for (ka, kb) in [(k0, k1), (k1, k2), (k2, k0)] {
                let ek = if ka < kb { (ka, kb) } else { (kb, ka) };
                edge_tris.entry(ek).or_default().push(ti);
            }
        }

        // Group smooth connected patches into semantic faces (up to 64 distinct faces per part)
        let mut tri_group = vec![usize::MAX; tris.len()];
        let mut group_count = 0usize;
        let mut queue = VecDeque::new();
        for start in 0..tris.len() {
            if tri_group[start] != usize::MAX {
                continue;
            }
            let gid = group_count;
            group_count += 1;
            tri_group[start] = gid;
            queue.push_back(start);
            while let Some(cur) = queue.pop_front() {
                let nc = tri_normals[cur];
                let [k0, k1, k2] = tri_keys[cur];
                for (ka, kb) in [(k0, k1), (k1, k2), (k2, k0)] {
                    let ek = if ka < kb { (ka, kb) } else { (kb, ka) };
                    if let Some(nbrs) = edge_tris.get(&ek) {
                        for &nb in nbrs {
                            if tri_group[nb] == usize::MAX && nc.dot(tri_normals[nb]) >= group_cos {
                                tri_group[nb] = gid;
                                queue.push_back(nb);
                            }
                        }
                    }
                }
            }
        }

        // Cap face metadata entries to keep large organic STLs responsive
        const MAX_FACES: usize = 64;
        let num_faces = group_count.min(MAX_FACES);
        let mut face_ids = Vec::with_capacity(num_faces);
        for g in 0..num_faces {
            let path = if g + 1 == MAX_FACES && group_count > MAX_FACES {
                format!("{part_name}.surface")
            } else {
                format!("{part_name}.face_{}", g + 1)
            };
            face_ids.push(pb.add_face(path, SurfaceKind::Plane, color, None, DiffTag::Unchanged));
        }

        for (ti, &[p0, p1, p2]) in tris.iter().enumerate() {
            let g = tri_group[ti].min(num_faces.saturating_sub(1));
            let fid = face_ids[g];
            let nt = tri_normals[ti];
            let smooth_n = |key: (i64, i64, i64)| -> Vec3 {
                let mut acc = Vec3::ZERO;
                if let Some(list) = vert_tris.get(&key) {
                    for &oti in list {
                        let on = tri_normals[oti];
                        if nt.dot(on) >= smooth_cos {
                            acc = acc.add(on);
                        }
                    }
                }
                if acc.len_sq() > 1e-6 {
                    acc.normalize()
                } else {
                    nt
                }
            };
            let [k0, k1, k2] = tri_keys[ti];
            pb.push_tri(fid, p0, p1, p2, smooth_n(k0), smooth_n(k1), smooth_n(k2));
        }

        pb.finish(&mut scene);
    }

    scene.finish()
}

// ============================================================================
// Pure-Rust ZIP Reader/Writer (Method 0 Stored + Method 8 Deflate)
// ============================================================================

fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn write_zip(entries: &[(&str, &[u8])]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let mut central = Vec::new();

    for &(name, data) in entries {
        let local_offset = out.len() as u32;
        let checksum = crc32(data);
        let mut enc = DeflateEncoder::new(Vec::new(), Compression::default());
        enc.write_all(data)
            .map_err(|e| format!("deflate write error: {e}"))?;
        let comp = enc
            .finish()
            .map_err(|e| format!("deflate finish error: {e}"))?;

        let name_b = name.as_bytes();
        let name_len = name_b.len() as u16;
        let comp_len = comp.len() as u32;
        let uncomp_len = data.len() as u32;

        // Local file header
        out.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed
        out.extend_from_slice(&0u16.to_le_bytes()); // flags
        out.extend_from_slice(&8u16.to_le_bytes()); // method: Deflate
        out.extend_from_slice(&0u16.to_le_bytes()); // mod time
        out.extend_from_slice(&0x599Cu16.to_le_bytes()); // mod date
        out.extend_from_slice(&checksum.to_le_bytes());
        out.extend_from_slice(&comp_len.to_le_bytes());
        out.extend_from_slice(&uncomp_len.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_b);
        out.extend_from_slice(&comp);

        // Central directory header
        central.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes()); // version made by
        central.extend_from_slice(&20u16.to_le_bytes()); // version needed
        central.extend_from_slice(&0u16.to_le_bytes()); // flags
        central.extend_from_slice(&8u16.to_le_bytes()); // method: Deflate
        central.extend_from_slice(&0u16.to_le_bytes()); // mod time
        central.extend_from_slice(&0x599Cu16.to_le_bytes()); // mod date
        central.extend_from_slice(&checksum.to_le_bytes());
        central.extend_from_slice(&comp_len.to_le_bytes());
        central.extend_from_slice(&uncomp_len.to_le_bytes());
        central.extend_from_slice(&name_len.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes()); // extra len
        central.extend_from_slice(&0u16.to_le_bytes()); // comment len
        central.extend_from_slice(&0u16.to_le_bytes()); // disk start
        central.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
        central.extend_from_slice(&0u32.to_le_bytes()); // external attrs
        central.extend_from_slice(&local_offset.to_le_bytes());
        central.extend_from_slice(name_b);
    }

    let cd_offset = out.len() as u32;
    let cd_size = central.len() as u32;
    let count = entries.len() as u16;
    out.extend_from_slice(&central);

    // End of Central Directory (EOCD)
    out.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    Ok(out)
}

fn read_zip(bytes: &[u8]) -> Result<Vec<(String, Vec<u8>)>, String> {
    if bytes.len() < 22 {
        return Err("ZIP/3MF file is too small".into());
    }
    let min_eocd = bytes.len().saturating_sub(65557);
    let mut eocd_pos = None;
    for i in (min_eocd..=bytes.len() - 22).rev() {
        if bytes[i..i + 4] == 0x0605_4b50u32.to_le_bytes() {
            eocd_pos = Some(i);
            break;
        }
    }
    let eocd = eocd_pos.ok_or_else(|| "invalid ZIP/3MF: EOCD header not found".to_string())?;
    let entry_count = u16::from_le_bytes([bytes[eocd + 10], bytes[eocd + 11]]) as usize;
    let cd_offset = u32::from_le_bytes([
        bytes[eocd + 16],
        bytes[eocd + 17],
        bytes[eocd + 18],
        bytes[eocd + 19],
    ]) as usize;

    let mut cursor = cd_offset;
    let mut out = Vec::with_capacity(entry_count);

    for _ in 0..entry_count {
        if cursor + 46 > bytes.len()
            || bytes[cursor..cursor + 4] != 0x0201_4b50u32.to_le_bytes()
        {
            return Err("corrupt ZIP/3MF central directory".into());
        }
        let method = u16::from_le_bytes([bytes[cursor + 10], bytes[cursor + 11]]);
        let comp_size = u32::from_le_bytes([
            bytes[cursor + 20],
            bytes[cursor + 21],
            bytes[cursor + 22],
            bytes[cursor + 23],
        ]) as usize;
        let name_len = u16::from_le_bytes([bytes[cursor + 28], bytes[cursor + 29]]) as usize;
        let extra_len = u16::from_le_bytes([bytes[cursor + 30], bytes[cursor + 31]]) as usize;
        let comment_len = u16::from_le_bytes([bytes[cursor + 32], bytes[cursor + 33]]) as usize;
        let local_off = u32::from_le_bytes([
            bytes[cursor + 42],
            bytes[cursor + 43],
            bytes[cursor + 44],
            bytes[cursor + 45],
        ]) as usize;

        let name_start = cursor + 46;
        if name_start + name_len > bytes.len() {
            return Err("corrupt ZIP/3MF filename".into());
        }
        let ename = String::from_utf8_lossy(&bytes[name_start..name_start + name_len]).to_string();
        cursor = name_start + name_len + extra_len + comment_len;

        if local_off + 30 > bytes.len()
            || bytes[local_off..local_off + 4] != 0x0403_4b50u32.to_le_bytes()
        {
            return Err(format!("corrupt local header for '{ename}'"));
        }
        let l_name_len =
            u16::from_le_bytes([bytes[local_off + 26], bytes[local_off + 27]]) as usize;
        let l_extra_len =
            u16::from_le_bytes([bytes[local_off + 28], bytes[local_off + 29]]) as usize;
        let data_start = local_off + 30 + l_name_len + l_extra_len;
        if data_start + comp_size > bytes.len() {
            return Err(format!("truncated payload for '{ename}'"));
        }
        let payload = &bytes[data_start..data_start + comp_size];

        let decoded = match method {
            0 => payload.to_vec(),
            8 => {
                let mut dec = DeflateDecoder::new(payload);
                let mut buf = Vec::new();
                dec.read_to_end(&mut buf)
                    .map_err(|e| format!("failed to inflate '{ename}': {e}"))?;
                buf
            }
            other => return Err(format!("unsupported ZIP compression method {other}")),
        };
        out.push((ename, decoded));
    }

    Ok(out)
}
