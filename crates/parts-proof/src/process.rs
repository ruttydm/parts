//! Classify manufacturing processes and apply CNC checks to declarative assemblies.

use crate::{CheckItem, CncDfmConfig, CncMachineMode, CncMaterial, evaluate_cnc_dfm};
use parts_geom::{PartKind, SceneMesh};
use parts_lang::{ModelKind, PartDoc};
use std::collections::{HashMap, HashSet};

/// The same set of non-FDM parts must be excluded from wall and overhang checks.
pub(super) struct ProcessScope {
    pub(super) non_fdm_ids: HashSet<u32>,
    pub(super) has_fdm_parts: bool,
}

pub(super) fn evaluate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    checks: &mut Vec<CheckItem>,
) -> ProcessScope {
    let (cnc_ids, sheet_ids, pcb_ids) = if matches!(doc.model_kind, ModelKind::Declarative) {
        classify_declarative_processes(doc, mesh)
    } else {
        (HashSet::new(), HashSet::new(), HashSet::new())
    };
    let mut non_fdm_ids: HashSet<u32> = HashSet::new();
    non_fdm_ids.extend(&cnc_ids);
    non_fdm_ids.extend(&sheet_ids);
    non_fdm_ids.extend(&pcb_ids);
    let has_fdm_parts = mesh
        .parts
        .iter()
        .any(|p| matches!(p.kind, PartKind::Printed) && !non_fdm_ids.contains(&p.part_id));

    if matches!(doc.model_kind, ModelKind::Declarative) && !cnc_ids.is_empty() {
        let cnc_mat = infer_cnc_material_for_parts(mesh, &cnc_ids);
        let cnc_cfg = CncDfmConfig {
            mode: CncMachineMode::Indexed3Plus2,
            material: cnc_mat,
            ..CncDfmConfig::default()
        };
        let cnc_rep = evaluate_cnc_dfm(doc, mesh, &cnc_cfg);
        checks.extend(cnc_rep.checks);
    }

    ProcessScope {
        non_fdm_ids,
        has_fdm_parts,
    }
}

/// Classify non-bought parts in a declarative `.parts` document into `(cnc_ids, sheet_ids, pcb_ids)`
/// from explicit `process = "cnc"|"sheet"|"pcb"`, `doc.sheet_decls`, and engineering material tags.
fn classify_declarative_processes(
    doc: &PartDoc,
    mesh: &SceneMesh,
) -> (HashSet<u32>, HashSet<u32>, HashSet<u32>) {
    let mut cnc_ids = HashSet::new();
    let mut sheet_ids = HashSet::new();
    let mut pcb_ids = HashSet::new();

    let declared_process: HashMap<String, String> = if !doc.source.is_empty()
        && let Ok(prog) = parts_lang::ast::parse_program(&doc.source, false)
    {
        prog.parts
            .into_iter()
            .filter_map(|p| p.process.map(|proc_s| (p.name, proc_s)))
            .collect()
    } else {
        HashMap::new()
    };
    let sheet_names: HashSet<&str> = doc
        .sheet_decls
        .iter()
        .map(|s| s.part_name.as_str())
        .collect();

    for p in &mesh.parts {
        if !matches!(p.kind, PartKind::Printed) {
            continue;
        }
        if let Some(proc_tag) = declared_process.get(&p.name) {
            match proc_tag.as_str() {
                "cnc" => {
                    cnc_ids.insert(p.part_id);
                    continue;
                }
                "sheet" => {
                    sheet_ids.insert(p.part_id);
                    continue;
                }
                "pcb" => {
                    pcb_ids.insert(p.part_id);
                    continue;
                }
                "print" => continue,
                _ => {}
            }
        }
        let mat = p.material.to_ascii_lowercase();
        if sheet_names.contains(p.name.as_str()) || mat.contains("sheet") || mat.contains("5052") {
            sheet_ids.insert(p.part_id);
        } else if mat.contains("fr4") || mat.contains("fr-4") || mat.contains("pcb") {
            pcb_ids.insert(p.part_id);
        } else if mat.contains("6061")
            || mat.contains("7075")
            || mat.contains("alum")
            || mat.contains("steel")
            || mat.contains("titanium")
            || mat.contains("ti-6al")
            || mat.contains("brass")
            || mat.contains("copper")
        {
            cnc_ids.insert(p.part_id);
        }
    }

    (cnc_ids, sheet_ids, pcb_ids)
}

fn infer_cnc_material_for_parts(mesh: &SceneMesh, cnc_ids: &HashSet<u32>) -> CncMaterial {
    for p in &mesh.parts {
        if !cnc_ids.contains(&p.part_id) {
            continue;
        }
        let m = p.material.to_ascii_lowercase();
        if m.contains("304") || m.contains("stainless") {
            return CncMaterial::Stainless304;
        } else if m.contains("steel") {
            return CncMaterial::MildSteel1018;
        } else if m.contains("brass") {
            return CncMaterial::Brass360;
        } else if m.contains("delrin") || m.contains("acetal") || m.contains("pom") {
            return CncMaterial::DelrinAcetal;
        } else if m.contains("7075") {
            return CncMaterial::Aluminum7075;
        } else if m.contains("6061") || m.contains("alum") {
            return CncMaterial::Aluminum6061;
        }
    }
    CncMaterial::Aluminum6061
}
