//! Check proof freshness, document units, face references, topology and calibration provenance.

use crate::rules::extract_must_face_refs;
use crate::{CalibrationProfile, CheckItem, DiagnosticCode, EvidenceKind, ProofOptions, Severity};
use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use std::collections::{HashMap, HashSet};

pub(super) fn freshness(opts: &ProofOptions, checks: &mut Vec<CheckItem>) {
    if let Some(expected_hash) = opts.expected_graph_hash {
        match opts.actual_graph_hash {
            Some(actual_hash) if actual_hash != expected_hash => {
                checks.push(CheckItem {
                    code: DiagnosticCode::Stale,
                    severity: Severity::Warn,
                    title: "Feature-graph proof freshness".into(),
                    face: None,
                    detail: format!(
                        "Cached proof evidence belongs to stale feature-graph hash 0x{actual_hash:016x} (current graph is 0x{expected_hash:016x}); rerun verification."
                    ),
                    measured: format!("0x{actual_hash:016x}"),
                    limit: format!("0x{expected_hash:016x}"),
                    evidence: EvidenceKind::Exact,
                    calibration: "DAG content hash".into(),
                });
            }
            None => {
                checks.push(CheckItem {
                    code: DiagnosticCode::Stale,
                    severity: Severity::Warn,
                    title: "Feature-graph proof freshness".into(),
                    face: None,
                    detail: format!(
                        "Proof evidence is missing an actual feature-graph hash (expected 0x{expected_hash:016x}); treat cached artifacts as stale."
                    ),
                    measured: "missing hash".into(),
                    limit: format!("0x{expected_hash:016x}"),
                    evidence: EvidenceKind::Exact,
                    calibration: "DAG content hash".into(),
                });
            }
            Some(_) => {}
        }
    }
}

pub(super) fn document(doc: &PartDoc, mesh: &SceneMesh, checks: &mut Vec<CheckItem>) {
    if !doc.unit_errors.is_empty() {
        checks.push(CheckItem {
            code: DiagnosticCode::Unit,
            severity: Severity::Fail,
            title: "Dimensional unit safety".into(),
            face: None,
            detail: doc.unit_errors.join(" | "),
            measured: format!("{} unit error(s)", doc.unit_errors.len()),
            limit: "0 unit mismatches".into(),
            evidence: EvidenceKind::Exact,
            calibration: "dimensional typecheck".into(),
        });
    }
    // ------------------------------------------------------------------------
    for err in &doc.ref_errors {
        checks.push(CheckItem {
            code: DiagnosticCode::Ref,
            severity: Severity::Fail,
            title: "Topological face reference".into(),
            face: extract_quoted_selector(err),
            detail: err.clone(),
            measured: "unresolved / ambiguous".into(),
            limit: "Unique exact face path".into(),
            evidence: EvidenceKind::Exact,
            calibration: "B-rep face lineage".into(),
        });
    }

    let mut checked_refs: HashSet<String> = HashSet::new();
    for rule in &doc.must_rules {
        for sel in extract_must_face_refs(&rule.raw) {
            if !checked_refs.insert(sel.clone()) {
                continue;
            }
            if let Some(ref_err) = validate_face_selector(mesh, &sel, rule.line) {
                checks.push(CheckItem {
                    code: DiagnosticCode::Ref,
                    severity: Severity::Fail,
                    title: "Proof face reference".into(),
                    face: Some(sel),
                    detail: ref_err,
                    measured: "unresolved / ambiguous".into(),
                    limit: "Unique exact face path".into(),
                    evidence: EvidenceKind::Exact,
                    calibration: "B-rep face lineage".into(),
                });
            }
        }
    }
}

pub(super) fn solids(mesh: &SceneMesh, checks: &mut Vec<CheckItem>) -> bool {
    let (topo_open_edges, topo_non_manifold_edges, bad_topo_parts) =
        verify_mesh_manifold_nondestructive(mesh);

    let mut open_parts: Vec<String> = mesh
        .parts
        .iter()
        .filter(|p| !p.watertight || p.volume_mm3 <= 0.0)
        .map(|p| p.name.clone())
        .collect();
    for bp in bad_topo_parts {
        if !open_parts.contains(&bp) {
            open_parts.push(bp);
        }
    }

    let total_vol_cm3: f32 = mesh.parts.iter().map(|p| p.volume_mm3).sum::<f32>() / 1000.0;
    let solid_ok = mesh.watertight
        && !mesh.parts.is_empty()
        && !mesh.indices.is_empty()
        && mesh.indices.len().is_multiple_of(3)
        && open_parts.is_empty()
        && topo_open_edges == 0
        && topo_non_manifold_edges == 0;

    checks.push(CheckItem {
        code: DiagnosticCode::Solid,
        severity: if solid_ok {
            Severity::Pass
        } else {
            Severity::Fail
        },
        title: "Watertight manifold solids".into(),
        face: None,
        detail: if solid_ok {
            format!(
                "All {} solid bodies are closed manifold shells with consistent outward winding (0 open, 0 non-manifold edges).",
                mesh.parts.len()
            )
        } else if mesh.parts.is_empty() || mesh.indices.is_empty() {
            "Scene contains zero valid solid triangle shells.".into()
        } else {
            format!(
                "Open or non-manifold topology detected ({topo_open_edges} open edge(s), {topo_non_manifold_edges} non-manifold edge(s)) in: {}.",
                if open_parts.is_empty() {
                    "mesh shell".to_string()
                } else {
                    open_parts.join(", ")
                }
            )
        },
        measured: if solid_ok {
            format!("{} parts · {:.1} cm³", mesh.parts.len(), total_vol_cm3)
        } else {
            format!("{topo_open_edges} open / {topo_non_manifold_edges} non-manifold")
        },
        limit: "0 open/non-manifold edges".into(),
        evidence: EvidenceKind::Exact,
        calibration: "exact topology".into(),
    });
    solid_ok
}

pub(super) fn calibration(cal: &CalibrationProfile, cal_label: &str, checks: &mut Vec<CheckItem>) {
    let cal_check = validate_calibration(cal);
    checks.push(CheckItem {
        code: DiagnosticCode::Cal,
        severity: if cal_check.is_ok() {
            Severity::Pass
        } else {
            Severity::Fail
        },
        title: "Printer calibration coupon".into(),
        face: None,
        detail: match &cal_check {
            Ok(()) => format!(
                "Calibrated on {} ({}, {:.2} mm nozzle) measured {} — XY bore shrink -{:.2} mm.",
                cal.printer,
                cal.material,
                cal.nozzle_mm,
                cal.calibrated_date,
                cal.xy_hole_shrink_mm
            ),
            Err(reason) => reason.clone(),
        },
        measured: if cal_check.is_ok() {
            format!(
                "shrink -{:.2} mm · {}",
                cal.xy_hole_shrink_mm, cal.calibrated_date
            )
        } else {
            "uncalibrated / stale".into()
        },
        limit: "Fresh dated coupon required".into(),
        evidence: EvidenceKind::Measured,
        calibration: cal_label.to_owned(),
    });
}

/// Non-destructive directed-edge manifold check per part (never welds or modifies vertices).
fn verify_mesh_manifold_nondestructive(mesh: &SceneMesh) -> (usize, usize, Vec<String>) {
    const QUANT_SCALE: f64 = 1000.0;
    type PosKey = (i64, i64, i64);
    type EdgeKey = (PosKey, PosKey);

    let quant = |p: [f32; 3]| -> PosKey {
        (
            (p[0] as f64 * QUANT_SCALE).round() as i64,
            (p[1] as f64 * QUANT_SCALE).round() as i64,
            (p[2] as f64 * QUANT_SCALE).round() as i64,
        )
    };

    let part_names: HashMap<u32, &str> = mesh
        .parts
        .iter()
        .map(|p| (p.part_id, p.name.as_str()))
        .collect();

    let mut edges_by_part: HashMap<u32, HashMap<EdgeKey, u32>> = HashMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= mesh.vertices.len() || i1 >= mesh.vertices.len() || i2 >= mesh.vertices.len() {
            return (1, 0, vec!["invalid_index".into()]);
        }
        let v0 = mesh.vertices[i0];
        let v1 = mesh.vertices[i1];
        let v2 = mesh.vertices[i2];
        let k0 = quant(v0.pos);
        let k1 = quant(v1.pos);
        let k2 = quant(v2.pos);
        if k0 == k1 || k1 == k2 || k2 == k0 {
            continue;
        }
        let map = edges_by_part.entry(v0.part_id).or_default();
        *map.entry((k0, k1)).or_insert(0) += 1;
        *map.entry((k1, k2)).or_insert(0) += 1;
        *map.entry((k2, k0)).or_insert(0) += 1;
    }

    let mut open_edges = 0usize;
    let mut non_manifold_edges = 0usize;
    let mut bad_parts = Vec::new();

    for p in &mesh.parts {
        let Some(map) = edges_by_part.get(&p.part_id) else {
            open_edges += 1;
            bad_parts.push(p.name.clone());
            continue;
        };
        let mut p_open = 0usize;
        let mut p_nm = 0usize;
        for (&(u, v), &cnt) in map {
            if cnt > 1 {
                p_nm += 1;
            }
            let opp = map.get(&(v, u)).copied().unwrap_or(0);
            if opp == 0 {
                p_open += 1;
            } else if opp > 1 {
                p_nm += 1;
            }
        }
        if p_open > 0 || p_nm > 0 {
            open_edges += p_open;
            non_manifold_edges += p_nm;
            bad_parts.push(
                part_names
                    .get(&p.part_id)
                    .copied()
                    .unwrap_or(&p.name)
                    .to_string(),
            );
        }
    }

    (open_edges, non_manifold_edges, bad_parts)
}

/// Validate calibration completeness and freshness (deterministic against 2026-12-28 baseline).
fn validate_calibration(cal: &CalibrationProfile) -> Result<(), String> {
    if cal.printer.trim().is_empty() || cal.material.trim().is_empty() {
        return Err(
            "Missing printer or material identity in calibration coupon; fits cannot be certified."
                .into(),
        );
    }
    if !cal.nozzle_mm.is_finite()
        || cal.nozzle_mm <= 0.0
        || !cal.min_wall_mm.is_finite()
        || cal.min_wall_mm <= 0.0
        || !cal.max_overhang_deg.is_finite()
        || cal.max_overhang_deg <= 0.0
    {
        return Err("Calibration coupon has invalid nozzle/wall/overhang parameters.".into());
    }
    let d = cal.calibrated_date.trim();
    if d.is_empty() {
        return Err(
            "Missing dated printer × material calibration coupon; printed bore fits cannot be certified."
                .into(),
        );
    }
    let Some(days) = parse_iso_date_days(d) else {
        return Err(format!(
            "Calibration date `{d}` is malformed (expected YYYY-MM-DD); reprint calibration coupon."
        ));
    };
    let ref_days = parse_iso_date_days("2026-12-28").unwrap();
    let age_days = ref_days - days;
    if age_days > 180 {
        return Err(format!(
            "Calibration coupon dated `{d}` is stale ({age_days} days old > 180 day limit) — reprint calibration coupon."
        ));
    }
    Ok(())
}

fn parse_iso_date_days(s: &str) -> Option<i64> {
    let mut parts = s.split('-');
    let y: i64 = parts.next()?.parse().ok()?;
    let m: i64 = parts.next()?.parse().ok()?;
    let d: i64 = parts.next()?.parse().ok()?;
    if parts.next().is_some() || !(1..=12).contains(&m) || !(1..=31).contains(&d) || y < 1970 {
        return None;
    }
    // Proleptic Gregorian serial day number
    let y_adj = y - if m <= 2 { 1 } else { 0 };
    let era = y_adj.div_euclid(400);
    let yoe = y_adj - era * 400;
    let m_adj = m + if m > 2 { -3 } else { 9 };
    let doy = (153 * m_adj + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    Some(era * 146_097 + doe)
}

fn validate_face_selector(mesh: &SceneMesh, selector: &str, line: usize) -> Option<String> {
    let exact: Vec<&str> = mesh
        .faces
        .iter()
        .filter(|f| f.path == selector)
        .map(|f| f.path.as_str())
        .collect();
    if exact.len() == 1 {
        return None;
    }
    if exact.len() > 1 {
        return Some(format!(
            "#REF! line {line}: Face selector '{selector}' matched {} faces ambiguously.",
            exact.len()
        ));
    }

    // Check split descendants (`selector#0`, `selector#1`, ...)
    let split_prefix = format!("{selector}#");
    let split_hits: Vec<&str> = mesh
        .faces
        .iter()
        .filter(|f| f.path.starts_with(&split_prefix))
        .map(|f| f.path.as_str())
        .collect();
    if split_hits.len() == 1 {
        return None;
    }
    if split_hits.len() > 1 {
        return Some(format!(
            "#REF! line {line}: Face selector '{selector}' is ambiguous after split (candidates: [{}]).",
            split_hits.join(", ")
        ));
    }

    let candidates = closest_face_candidates(mesh, selector, 5);
    Some(format!(
        "#REF! line {line}: Face selector '{selector}' not found in scene. Closest candidates: [{}].",
        candidates.join(", ")
    ))
}

fn closest_face_candidates(mesh: &SceneMesh, selector: &str, limit: usize) -> Vec<String> {
    let sel_lower = selector.to_ascii_lowercase();
    let (sel_part, sel_role) = sel_lower.split_once('.').unwrap_or((&sel_lower, ""));

    let mut scored: Vec<(usize, &str)> = mesh
        .faces
        .iter()
        .map(|f| {
            let fl = f.path.to_ascii_lowercase();
            let mut score = edit_distance(&sel_lower, &fl);
            if !sel_part.is_empty() && fl.starts_with(&format!("{sel_part}.")) {
                score = score.saturating_sub(4);
            }
            if !sel_role.is_empty() && fl.contains(sel_role) {
                score = score.saturating_sub(3);
            }
            (score, f.path.as_str())
        })
        .collect();
    scored.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(b.1)));
    scored
        .into_iter()
        .take(limit)
        .map(|(_, p)| p.to_string())
        .collect()
}

fn edit_distance(a: &str, b: &str) -> usize {
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    let mut cur = vec![0usize; b.len() + 1];
    for (i, &ca) in a.iter().enumerate() {
        cur[0] = i + 1;
        for (j, &cb) in b.iter().enumerate() {
            let cost = usize::from(ca != cb);
            cur[j + 1] = (prev[j + 1] + 1).min(cur[j] + 1).min(prev[j] + cost);
        }
        std::mem::swap(&mut prev, &mut cur);
    }
    prev[b.len()]
}

fn extract_quoted_selector(msg: &str) -> Option<String> {
    let start = msg.find('\'')?;
    let rest = &msg[start + 1..];
    let end = rest.find('\'')?;
    Some(rest[..end].to_string())
}
