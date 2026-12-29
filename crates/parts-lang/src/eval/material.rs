//! Resolve material, density and color defaults and preserve part metadata through modeling operations.

use crate::ast::{PartDecl, PartsProgram};
use parts_geom::{BRepSolid, Vec3};

const DENSITY_PETG: f32 = 1.27;
const DENSITY_PLA: f32 = 1.24;
const DENSITY_ABS: f32 = 1.04;
const DENSITY_NYLON: f32 = 1.14;
const DENSITY_PA12_CF: f32 = 1.18;
const DENSITY_TPU: f32 = 1.21;
const DENSITY_ALUMINUM: f32 = 2.70;
const DENSITY_ALUMINUM_5052: f32 = 2.68;
const DENSITY_ALUMINUM_7075: f32 = 2.81;
const DENSITY_STEEL: f32 = 7.85;
const DENSITY_BRASS: f32 = 8.47;
const DENSITY_COPPER: f32 = 8.96;
const DENSITY_TITANIUM: f32 = 4.43;
const DENSITY_PCB_FR4: f32 = 1.85;

fn apply_part_meta(
    solid: &mut BRepSolid,
    material: &str,
    color: [f32; 3],
    explode_dir: Vec3,
    density: f32,
) {
    solid.material = material.to_string();
    solid.color = color;
    solid.explode_dir = explode_dir;
    solid.density_g_cm3 = density;
    for f in &mut solid.faces {
        f.color = color;
    }
}

pub(super) fn parse_hex_color(hex: &str) -> Option<[f32; 3]> {
    let h = hex.trim().trim_start_matches('#');
    if h.len() != 6 {
        return None;
    }
    let r = u8::from_str_radix(&h[0..2], 16).ok()?;
    let g = u8::from_str_radix(&h[2..4], 16).ok()?;
    let b = u8::from_str_radix(&h[4..6], 16).ok()?;
    Some([r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0])
}

fn default_part_color(index: usize) -> [f32; 3] {
    const PALETTE: &[[f32; 3]] = &[
        [0.88, 0.46, 0.24], // warm terracotta PETG
        [0.29, 0.56, 0.78], // slate blue PETG
        [0.36, 0.68, 0.52], // sage green
        [0.78, 0.62, 0.30], // amber ochre
        [0.58, 0.48, 0.72], // muted violet
    ];
    PALETTE[index % PALETTE.len()]
}

pub(super) fn default_part_color_for_process(process: Option<&str>, index: usize) -> [f32; 3] {
    match process {
        Some("cnc") => [0.76, 0.79, 0.83],
        Some("sheet") => [0.72, 0.76, 0.80],
        Some("pcb") => [0.13, 0.44, 0.25],
        _ => default_part_color(index),
    }
}

pub(super) fn resolve_part_material_and_density(
    part: &PartDecl,
    prog: &PartsProgram,
    inferred_process: Option<&str>,
) -> (String, f32) {
    if let Some(ref explicit_mat) = part.material {
        return (explicit_mat.clone(), density_for_material(explicit_mat));
    }
    let effective_proc = part.process.as_deref().or(inferred_process);
    match effective_proc {
        Some("cnc") => ("6061-T6 Aluminum".to_string(), DENSITY_ALUMINUM),
        Some("sheet") => ("5052-H32 Aluminum Sheet".to_string(), DENSITY_ALUMINUM_5052),
        Some("pcb") => ("FR4 PCB".to_string(), DENSITY_PCB_FR4),
        _ => {
            let mat = prog.material.clone().unwrap_or_else(|| "PETG".into());
            let d = density_for_material(&mat);
            (mat, d)
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn apply_resolved_part_meta(
    solid: &mut BRepSolid,
    part: &PartDecl,
    prog: &PartsProgram,
    base_material: &str,
    base_density: f32,
    base_color: [f32; 3],
    explode_dir: Vec3,
    part_index: usize,
) {
    let inferred_proc = solid.metadata.get("process").cloned();
    let effective_proc = part.process.as_deref().or(inferred_proc.as_deref());

    let (mat, density) = if part.material.is_some() {
        (base_material.to_string(), base_density)
    } else if let Some(sheet_mat) = solid.metadata.get("sheet_material").cloned() {
        let d = density_for_material(&sheet_mat);
        (sheet_mat, d)
    } else if part.process.is_none() && inferred_proc.is_some() {
        resolve_part_material_and_density(part, prog, inferred_proc.as_deref())
    } else {
        (base_material.to_string(), base_density)
    };

    let color = if part.color_hex.is_some() {
        base_color
    } else {
        default_part_color_for_process(effective_proc, part_index)
    };

    apply_part_meta(solid, &mat, color, explode_dir, density);
    if let Some(proc_tag) = effective_proc {
        solid
            .metadata
            .insert("process".to_string(), proc_tag.to_string());
    }
}

pub(super) fn preserve_solid_metadata(src: &BRepSolid, dst: &mut BRepSolid) {
    for (k, v) in &src.metadata {
        dst.metadata.entry(k.clone()).or_insert_with(|| v.clone());
    }
}

fn density_for_material(mat: &str) -> f32 {
    let m = mat.to_ascii_lowercase();
    if m.contains("fr4") || m.contains("fr-4") || m.contains("pcb") {
        DENSITY_PCB_FR4
    } else if m.contains("5052") {
        DENSITY_ALUMINUM_5052
    } else if m.contains("7075") {
        DENSITY_ALUMINUM_7075
    } else if m.contains("alum") || m.contains("6061") {
        DENSITY_ALUMINUM
    } else if m.contains("titanium") || m.contains("ti-6al") {
        DENSITY_TITANIUM
    } else if m.contains("copper") {
        DENSITY_COPPER
    } else if m.contains("brass") {
        DENSITY_BRASS
    } else if m.contains("steel") {
        DENSITY_STEEL
    } else if m.contains("pa12") || m.contains("cf") {
        DENSITY_PA12_CF
    } else if m.contains("nylon") || m.contains("pa6") || m.contains("pa") {
        DENSITY_NYLON
    } else if m.contains("tpu") {
        DENSITY_TPU
    } else if m.contains("pla") {
        DENSITY_PLA
    } else if m.contains("abs") || m.contains("asa") {
        DENSITY_ABS
    } else {
        DENSITY_PETG
    }
}
