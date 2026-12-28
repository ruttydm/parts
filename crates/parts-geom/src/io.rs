use crate::builder::{EdgeKey, PosKey, SceneBuilder, quantize};
use crate::{DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use flate2::Compression;
use flate2::read::DeflateDecoder;
use flate2::write::DeflateEncoder;
use std::collections::{HashMap, VecDeque};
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
    let mut out = String::with_capacity(16384);
    let safe_title = step_escape(&mesh.name);
    let _ = writeln!(out, "ISO-10303-21;");
    let _ = writeln!(out, "HEADER;");
    let _ = writeln!(
        out,
        "FILE_DESCRIPTION(('parts AP214 faceted B-rep export'),'2;1');"
    );
    let _ = writeln!(
        out,
        "FILE_NAME('{safe_title}.step','2026-12-28T00:00:00',('parts'),('Ginger Media'),'parts-geom 0.1','parts','');"
    );
    let _ = writeln!(out, "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));");
    let _ = writeln!(out, "ENDSEC;");
    let _ = writeln!(out, "DATA;");

    // Standard AP214 geometric context (millimeters, radians)
    let _ = writeln!(out, "#1 = APPLICATION_CONTEXT('automotive design');");
    let _ = writeln!(
        out,
        "#2 = APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);"
    );
    let _ = writeln!(out, "#3 = PRODUCT_CONTEXT('',#1,'mechanical');");
    let _ = writeln!(out, "#4 = PRODUCT('{safe_title}','{safe_title}','',(#3));");
    let _ = writeln!(out, "#5 = PRODUCT_DEFINITION_FORMATION('','',#4);");
    let _ = writeln!(
        out,
        "#6 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');"
    );
    let _ = writeln!(out, "#7 = PRODUCT_DEFINITION('design','',#5,#6);");
    let _ = writeln!(out, "#8 = PRODUCT_DEFINITION_SHAPE('','',#7);");
    let _ = writeln!(out, "#9 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );");
    let _ = writeln!(
        out,
        "#10 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );"
    );
    let _ = writeln!(
        out,
        "#11 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );"
    );
    let _ = writeln!(
        out,
        "#12 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-04),#9,'distance_accuracy_value','confusion accuracy');"
    );
    let _ = writeln!(
        out,
        "#13 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#12)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#9,#10,#11)) REPRESENTATION_CONTEXT('Context3D','3D Context with UNIT and UNCERTAINTY') );"
    );

    let mut next_id = 20usize;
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

    let mut brep_ids = Vec::new();
    for part in &mesh.parts {
        let Some(tris) = part_tris.get(&part.part_id) else {
            continue;
        };
        if tris.is_empty() {
            continue;
        }
        let pname = step_escape(&part.name);

        // Deduplicate CARTESIAN_POINT per part
        let mut pt_map: HashMap<(i64, i64, i64), usize> = HashMap::new();
        let mut face_ids = Vec::with_capacity(tris.len());

        for &[p0, p1, p2] in tris {
            let mut pids = [0usize; 3];
            for (slot, p) in [p0, p1, p2].into_iter().enumerate() {
                let key = quantize(p);
                let pid = *pt_map.entry(key).or_insert_with(|| {
                    let id = next_id;
                    next_id += 1;
                    let _ = writeln!(
                        out,
                        "#{id} = CARTESIAN_POINT('',({:.5},{:.5},{:.5}));",
                        p.x, p.y, p.z
                    );
                    id
                });
                pids[slot] = pid;
            }
            if pids[0] == pids[1] || pids[1] == pids[2] || pids[2] == pids[0] {
                continue;
            }

            let e1 = p1.sub(p0);
            let e2 = p2.sub(p0);
            let n = e1.cross(e2).normalize();
            let ref_d = e1.normalize();

            let dir_n = next_id;
            let dir_r = next_id + 1;
            let ax_id = next_id + 2;
            let pl_id = next_id + 3;
            let loop_id = next_id + 4;
            let bnd_id = next_id + 5;
            let af_id = next_id + 6;
            next_id += 7;

            let _ = writeln!(
                out,
                "#{dir_n} = DIRECTION('',({:.6},{:.6},{:.6}));",
                n.x, n.y, n.z
            );
            let _ = writeln!(
                out,
                "#{dir_r} = DIRECTION('',({:.6},{:.6},{:.6}));",
                ref_d.x, ref_d.y, ref_d.z
            );
            let _ = writeln!(
                out,
                "#{ax_id} = AXIS2_PLACEMENT_3D('',#{},#{dir_n},#{dir_r});",
                pids[0]
            );
            let _ = writeln!(out, "#{pl_id} = PLANE('',#{ax_id});");
            let _ = writeln!(
                out,
                "#{loop_id} = POLY_LOOP('',(#{},#{},#{}));",
                pids[0], pids[1], pids[2]
            );
            let _ = writeln!(out, "#{bnd_id} = FACE_OUTER_BOUND('',#{loop_id},.T.);");
            let _ = writeln!(
                out,
                "#{af_id} = ADVANCED_FACE('',(#{bnd_id}),#{pl_id},.T.);"
            );
            face_ids.push(af_id);
        }

        if face_ids.is_empty() {
            continue;
        }
        let shell_id = next_id;
        let brep_id = next_id + 1;
        next_id += 2;
        let face_list: Vec<String> = face_ids.iter().map(|id| format!("#{id}")).collect();
        let _ = writeln!(
            out,
            "#{shell_id} = CLOSED_SHELL('{pname}',({}));",
            face_list.join(",")
        );
        let _ = writeln!(
            out,
            "#{brep_id} = MANIFOLD_SOLID_BREP('{pname}',#{shell_id});"
        );
        brep_ids.push(brep_id);
    }

    let rep_id = next_id;
    let sdr_id = next_id + 1;
    let brep_list: Vec<String> = brep_ids.iter().map(|id| format!("#{id}")).collect();
    let _ = writeln!(
        out,
        "#{rep_id} = ADVANCED_BREP_SHAPE_REPRESENTATION('{safe_title}',({}),#13);",
        brep_list.join(",")
    );
    let _ = writeln!(out, "#{sdr_id} = SHAPE_DEFINITION_REPRESENTATION(#8,#{rep_id});");
    let _ = writeln!(out, "ENDSEC;");
    let _ = writeln!(out, "END-ISO-10303-21;");

    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| format!("failed to create directory: {e}"))?;
    }
    fs::write(path, out.as_bytes())
        .map_err(|e| format!("failed to write STEP '{}': {e}", path.display()))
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

    // Helper to resolve loop (POLY_LOOP or EDGE_LOOP) into ordered 3D vertices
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
            let oe_refs = extract_step_refs(&ent.args);
            let mut loop_pts = Vec::new();
            for oe_id in oe_refs {
                let Some(oe) = entities.get(&oe_id) else {
                    continue;
                };
                if oe.kind != "ORIENTED_EDGE" {
                    continue;
                }
                let oe_refs_inner = extract_step_refs(&oe.args);
                let Some(&ec_id) = oe_refs_inner.first() else {
                    continue;
                };
                let oe_same = !oe.args.contains(".F.");
                let Some(ec) = entities.get(&ec_id) else {
                    continue;
                };
                let ec_refs = extract_step_refs(&ec.args);
                if ec_refs.len() < 2 {
                    continue;
                }
                let ec_same = !ec.args.contains(".F.");
                let forward = oe_same == ec_same;
                let (v_start, v_end) = if forward {
                    (ec_refs[0], ec_refs[1])
                } else {
                    (ec_refs[1], ec_refs[0])
                };

                // Check if curve is a CIRCLE (sample arc / full circle cleanly!)
                if let Some(&curve_id) = ec_refs.get(2)
                    && let Some(curve) = entities.get(&curve_id)
                    && curve.kind == "CIRCLE"
                {
                    let crefs = extract_step_refs(&curve.args);
                    if let Some(&ax_id) = crefs.first()
                        && let Some(&(c, z_ax, x_ax)) = axes.get(&ax_id)
                        && let Some(rad) = parse_last_step_float(&curve.args)
                    {
                        let y_ax = z_ax.cross(x_ax).normalize();
                        if v_start == v_end {
                            // Full closed circle loop
                            let segs = 24usize;
                            for s in 0..segs {
                                let a = (s as f32 / segs as f32)
                                    * std::f32::consts::TAU
                                    * if forward { 1.0 } else { -1.0 };
                                loop_pts.push(
                                    c.add(x_ax.scale(rad * a.cos()))
                                        .add(y_ax.scale(rad * a.sin())),
                                );
                            }
                            continue;
                        } else if let (Some(&p0), Some(&p1)) =
                            (vertex_pt.get(&v_start), vertex_pt.get(&v_end))
                        {
                            let d0 = p0.sub(c);
                            let d1 = p1.sub(c);
                            let a0 = d0.dot(y_ax).atan2(d0.dot(x_ax));
                            let mut a1 = d1.dot(y_ax).atan2(d1.dot(x_ax));
                            if forward && a1 <= a0 {
                                a1 += std::f32::consts::TAU;
                            } else if !forward && a1 >= a0 {
                                a1 -= std::f32::consts::TAU;
                            }
                            let steps = 8usize;
                            for s in 0..steps {
                                let a = a0 + (a1 - a0) * (s as f32 / steps as f32);
                                loop_pts.push(
                                    c.add(x_ax.scale(rad * a.cos()))
                                        .add(y_ax.scale(rad * a.sin())),
                                );
                            }
                            continue;
                        }
                    }
                }

                if let Some(&p) = vertex_pt.get(&v_start) {
                    loop_pts.push(p);
                }
            }
            return loop_pts;
        }
        Vec::new()
    };

    // Helper to triangulate a single ADVANCED_FACE / FACE_SURFACE
    let face_to_tris = |fid: usize| -> Vec<[Vec3; 3]> {
        let Some(fent) = entities.get(&fid) else {
            return Vec::new();
        };
        if fent.kind != "ADVANCED_FACE" && fent.kind != "FACE_SURFACE" {
            return Vec::new();
        }
        let f_refs = extract_step_refs(&fent.args);
        if f_refs.is_empty() {
            return Vec::new();
        }
        let same_sense = !fent.args.trim_end().ends_with(".F.");
        let surf_id = *f_refs.last().unwrap();
        let surf = entities.get(&surf_id);
        let bound_ids = &f_refs[..f_refs.len().saturating_sub(1)];

        // Special handling for cylindrical faces with two circular bounds!
        if let Some(s) = surf
            && s.kind == "CYLINDRICAL_SURFACE"
            && bound_ids.len() >= 2
        {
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
                let n = loops[0].len();
                let mut tris = Vec::with_capacity(n * 2);
                for i in 0..n {
                    let j = (i + 1) % n;
                    let a0 = loops[0][i];
                    let a1 = loops[0][j];
                    let b0 = loops[1][i];
                    let b1 = loops[1][j];
                    if same_sense {
                        tris.push([a0, a1, b1]);
                        tris.push([a0, b1, b0]);
                    } else {
                        tris.push([a0, b1, a1]);
                        tris.push([a0, b0, b1]);
                    }
                }
                return tris;
            }
        }

        let mut tris = Vec::new();
        for &bid in bound_ids {
            let Some(bent) = entities.get(&bid) else {
                continue;
            };
            if bent.kind != "FACE_OUTER_BOUND" && bent.kind != "FACE_BOUND" {
                continue;
            }
            let b_orient = !bent.args.contains(".F.");
            let Some(&lid) = extract_step_refs(&bent.args).first() else {
                continue;
            };
            let mut pts = resolve_loop(lid);
            if pts.len() < 3 {
                continue;
            }
            if !(same_sense == b_orient) {
                pts.reverse();
            }
            // Check orientation against PLANE axis if present
            if let Some(s) = surf
                && s.kind == "PLANE"
                && let Some(&ax_id) = extract_step_refs(&s.args).first()
                && let Some(&(_, z_ax, _)) = axes.get(&ax_id)
            {
                let expected_n = if same_sense { z_ax } else { z_ax.scale(-1.0) };
                let tri_n = pts[1].sub(pts[0]).cross(pts[2].sub(pts[0]));
                if tri_n.dot(expected_n) < 0.0 {
                    pts.reverse();
                }
            }
            for k in 1..(pts.len() - 1) {
                tris.push([pts[0], pts[k], pts[k + 1]]);
            }
        }
        tris
    };

    // Group faces by MANIFOLD_SOLID_BREP / FACETED_BREP / CLOSED_SHELL
    let mut parts: Vec<(String, Vec<[Vec3; 3]>)> = Vec::new();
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
        let mut tris = Vec::new();
        for fid in extract_step_refs(&shell.args) {
            tris.extend(face_to_tris(fid));
        }
        if !tris.is_empty() {
            parts.push((pname, tris));
        }
    }

    // Fallback: collect all ADVANCED_FACE / FACE_SURFACE directly
    if parts.is_empty() {
        let mut fids: Vec<usize> = entities
            .iter()
            .filter(|(_, e)| e.kind == "ADVANCED_FACE" || e.kind == "FACE_SURFACE")
            .map(|(&id, _)| id)
            .collect();
        fids.sort_unstable();
        let mut tris = Vec::new();
        for fid in fids {
            tris.extend(face_to_tris(fid));
        }
        if !tris.is_empty() {
            parts.push((name.to_string(), tris));
        }
    }

    // Second fallback: triangulate standalone POLY_LOOP entities if no ADVANCED_FACE
    if parts.is_empty() {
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
            parts.push((name.to_string(), tris));
        }
    }

    if parts.is_empty() {
        return Err("STEP file contained no readable faceted or analytic faces".into());
    }
    Ok(build_imported_scene(name, parts))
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

fn step_escape(s: &str) -> String {
    s.replace('\'', "''")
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
