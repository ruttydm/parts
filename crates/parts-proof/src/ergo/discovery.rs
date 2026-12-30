//! Resolve purchased hardware, semantic bores, KiCad pads and wire endpoints.
use super::{DIN_911, ErgoReport, ErgoSpec, HexKey, SolderSite, collision::socket_sku, finite};
use parts_geom::{FaceMeta, SceneMesh, SurfaceKind, Vec3};
use parts_lang::{PartDoc, load_doc_boards};
use std::collections::BTreeMap;

pub(super) struct Socket {
    pub name: String,
    pub head: Vec3,
    pub axis: Vec3,
    pub key: HexKey,
    pub part: Option<u32>,
}

fn metric(s: &str) -> Option<f32> {
    s.match_indices('m').find_map(|(i, _)| {
        let tail = &s[i + 1..];
        let n = tail
            .bytes()
            .take_while(|c| c.is_ascii_digit() || *c == b'.')
            .count();
        tail[..n].trim_end_matches('.').parse().ok()
    })
}

fn key(d: f32) -> Option<HexKey> {
    DIN_911
        .iter()
        .copied()
        .find(|k| (k.thread_mm - d).abs() < 0.05)
}

/// Center the tessellation in two transverse directions and take the outer
/// axial extreme. World AABB centers alone are biased on tilted screws.
fn mouth(points: impl Iterator<Item = Vec3>, axis: Vec3) -> Option<Vec3> {
    let u = axis
        .cross(if axis.x.abs() < 0.9 { Vec3::X } else { Vec3::Y })
        .normalize();
    let v = axis.cross(u);
    let mut bounds = parts_geom::Aabb::EMPTY;
    for p in points {
        bounds.include_point(Vec3::new(p.dot(u), p.dot(v), p.dot(axis)));
    }
    let c = bounds.center();
    bounds
        .is_valid()
        .then(|| u.scale(c.x).add(v.scale(c.y)).add(axis.scale(bounds.max.z)))
}

pub(super) fn sockets(mesh: &SceneMesh, r: &mut ErgoReport) -> Vec<Socket> {
    let mut out = Vec::new();
    for p in &mesh.parts {
        let Some(sku) = socket_sku(&p.kind) else {
            continue;
        };
        let Some(key) = metric(&sku).and_then(key) else {
            r.unknown(&p.name, "unsupported DIN 912 thread");
            continue;
        };
        let faces = mesh.faces.iter().filter(|f| f.part_id == p.part_id);
        let role = |s: &str| faces.clone().find(|f| f.path.ends_with(s));
        let hint = match (role(".head"), role(".shank")) {
            (Some(h), Some(s)) => h.centroid.sub(s.centroid),
            _ => p.explode_dir,
        };
        let mut axis = faces
            .filter_map(|f| match f.kind {
                SurfaceKind::Cylinder { axis, radius } => Some((radius, axis)),
                _ => None,
            })
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map_or(hint, |(_, axis)| axis);
        if !finite(axis) || axis.len() < 1e-6 {
            r.unknown(&p.name, "missing socket axis");
            continue;
        }
        axis = axis.normalize();
        if axis.dot(hint) < 0. {
            axis = axis.scale(-1.);
        }
        let points = mesh
            .vertices
            .iter()
            .filter(|v| v.part_id == p.part_id)
            .map(|v| Vec3::from_array(v.pos));
        let Some(head) = mouth(points, axis) else {
            r.unknown(&p.name, "missing head geometry");
            continue;
        };
        out.push(Socket {
            name: p.name.clone(),
            head,
            axis,
            key,
            part: Some(p.part_id),
        });
    }
    for f in &mesh.faces {
        let SurfaceKind::Cylinder { radius, axis } = f.kind else {
            continue;
        };
        let path = f.path.to_lowercase();
        if !(path.contains("thread") || path.contains("tapped") || path.contains(".tap_"))
            || f.is_bought
        {
            continue;
        }
        let diameter = metric(&path).unwrap_or(2. * radius);
        let points = mesh
            .vertices
            .iter()
            .filter(|v| v.face_id == f.face_id)
            .map(|v| Vec3::from_array(v.pos));
        if !finite(axis) || axis.len() < 1e-6 {
            r.unknown(&f.path, "invalid bore axis");
        } else if let Some(head) = mouth(points, axis.normalize()) {
            bore(&mut out, &f.path, head, axis.normalize(), diameter, r);
        } else {
            r.unknown(&f.path, "missing bore geometry");
        }
    }
    // parts_geom::helical_thread internal sleeves have annular caps, outer
    // facets and a faceted core. External threads have no outer sleeve.
    for p in &mesh.parts {
        let Some(core) = mesh.face_by_path(&format!("{}.core", p.name)) else {
            continue;
        };
        if mesh.face_by_path(&format!("{}.outer", p.name)).is_none()
            || mesh
                .face_by_path(&format!("{}.thread_flank_upper", p.name))
                .is_none()
        {
            continue;
        }
        let Some(top) = mesh.face_by_path(&format!("{}.top", p.name)) else {
            continue;
        };
        let axis = top.normal.normalize();
        let head = top.centroid;
        let radius = mesh
            .vertices
            .iter()
            .filter(|v| v.face_id == core.face_id)
            .map(|v| Vec3::from_array(v.pos).sub(head).cross(axis).len())
            .fold(0., f32::max);
        bore(&mut out, &p.name, head, axis, radius * 2., r);
    }
    out
}

fn bore(out: &mut Vec<Socket>, name: &str, head: Vec3, axis: Vec3, d: f32, r: &mut ErgoReport) {
    let Some(key) = key(d) else {
        r.unknown(
            name,
            "unsupported thread, include metric designation in bore name",
        );
        return;
    };
    if out.iter().any(|s| {
        let delta = s.head.sub(head);
        s.axis.dot(axis) > 0.999 && delta.cross(axis).len() < 0.1 && delta.dot(axis).abs() < 2. * d
    }) {
        return;
    }
    out.push(Socket {
        name: name.into(),
        head,
        axis,
        key,
        part: None,
    });
}

fn face_site(f: &FaceMeta) -> SolderSite {
    SolderSite {
        name: f.path.clone(),
        position_mm: f.centroid,
        normal: f.normal,
        approach_side: None,
    }
}

pub(super) fn sites(
    doc: &PartDoc,
    mesh: &SceneMesh,
    spec: &ErgoSpec,
    r: &mut ErgoReport,
) -> Vec<SolderSite> {
    let mut sites = BTreeMap::new();
    for f in &mesh.faces {
        let path = f.path.to_lowercase();
        if path.split(['.', '_', '[']).any(|s| {
            matches!(s, "pad" | "terminal" | "termination" | "solder")
                || s.strip_prefix("pad")
                    .is_some_and(|s| s.parse::<u32>().is_ok())
        }) {
            sites.insert(f.path.clone(), face_site(f));
        }
    }
    let boards = load_doc_boards(doc, None);
    for decl in &doc.boards {
        if !boards.iter().any(|(name, _, _)| *name == decl.alias) {
            r.unknown(&decl.alias, "could not load KiCad board");
        }
    }
    let mut pad_counts = BTreeMap::new();
    for (alias, board, origin) in boards {
        for pad in board.pads {
            // Through-hole joints are serviced from the opposite component side.
            let back = if pad.is_thru_hole {
                !board
                    .components
                    .iter()
                    .any(|c| c.refdes == pad.refdes && c.side == parts_geom::BoardSide::Back)
            } else {
                pad.layers.iter().any(|s| s == "B.Cu")
            };
            let z = if back { 0. } else { board.thickness_mm };
            // Multiple pads can share an electrical pin, e.g. connector tabs.
            let mut name = format!("{alias}.{}.{}", pad.refdes, pad.pad_number);
            let occurrence = pad_counts.entry(name.clone()).or_insert(0_u32);
            *occurrence += 1;
            if *occurrence > 1 {
                name.push_str(&format!("[{occurrence}]"));
            }
            sites.insert(
                name.clone(),
                SolderSite {
                    name,
                    position_mm: origin.add(Vec3::new(pad.center_xy.x, pad.center_xy.y, z)),
                    normal: Vec3::Z.scale(if back { -1. } else { 1. }),
                    approach_side: None,
                },
            );
        }
    }
    for site in &spec.solder_sites {
        sites.insert(site.name.clone(), site.clone());
    }
    for wire in &doc.wires {
        for label in [&wire.from, &wire.to] {
            if sites.contains_key(label) {
                continue;
            }
            if let Some(face) = mesh
                .faces
                .iter()
                .find(|f| f.path.eq_ignore_ascii_case(label))
            {
                sites.insert(label.clone(), face_site(face));
            } else {
                r.unknown(label, "wire termination needs a face, pad or explicit site");
            }
        }
    }
    sites.into_values().collect()
}
