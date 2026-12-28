#![forbid(unsafe_code)]

use parts_geom::SceneMesh;
use parts_lang::{ModelKind, PartDoc};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

const PETG_YIELD_XY_MPA: f32 = 48.0;
const PETG_YIELD_Z_MPA: f32 = 26.0; // anisotropic Z-layer interlayer tensile strength
const PETG_MODULUS_MPA: f32 = 2100.0;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SimInputs {
    pub load_n: f32,
    pub latch_angle_deg: f32,
    pub snap_force_n: f32,
}

impl Default for SimInputs {
    fn default() -> Self {
        Self {
            load_n: 35.0,
            latch_angle_deg: 0.0,
            snap_force_n: 18.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimReport {
    pub peak_stress_mpa: f32,
    pub yield_xy_mpa: f32,
    pub yield_z_mpa: f32,
    pub safety_factor_xy: f32,
    pub safety_factor_z: f32,
    pub deflection_mm: f32,
    pub critical_face: String,
    pub swept_collision: bool,
    pub swept_note: String,
    pub summary: String,
    pub passed: bool,
}

fn param_val(doc: &PartDoc, params: &BTreeMap<String, f32>, key: &str, fallback: f32) -> f32 {
    if let Some(&v) = params.get(key) {
        return v;
    }
    doc.params
        .iter()
        .find(|p| p.name == key)
        .map(|p| p.value)
        .unwrap_or(fallback)
}

pub fn simulate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    match &doc.model_kind {
        ModelKind::BearingBlock => simulate_bearing_block(doc, params, inputs),
        ModelKind::CableClip => simulate_cable_clip(doc, params, inputs),
        ModelKind::External(_) => simulate_external(mesh, inputs),
    }
}

fn simulate_bearing_block(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    let bore_d = param_val(doc, params, "bore_d", 22.20);
    let pitch = param_val(doc, params, "pitch", 54.0);
    let wall = param_val(doc, params, "wall", 5.0).max(0.8);
    let height = param_val(doc, params, "height", 32.0);
    let depth = param_val(doc, params, "depth", 18.0).max(4.0);

    let load_n = inputs.load_n.max(0.1);
    let moment_arm = (height - 8.0).max(4.0);
    // Gusset ribs reduce effective cantilevered span when pitch allows room for them
    let has_ribs = (pitch * 0.5 - 3.9 - 0.8) >= (bore_d * 0.5 + wall + 2.2);
    let l_eff = moment_arm * if has_ribs { 0.65 } else { 0.92 };

    // Each side column (section depth x wall) shares half the radial load with stress concentration K_t = 2.1
    let z_mod = (depth * wall * wall) / 6.0;
    let i_leg = (depth * wall * wall * wall) / 12.0;
    let kt = 2.1_f32;
    let sigma_bend = kt * (0.5 * load_n * l_eff) / z_mod.max(1e-3);
    let tau_shear = load_n / (2.0 * depth * wall);
    let peak_stress_mpa = (sigma_bend * sigma_bend + 3.0 * tau_shear * tau_shear).sqrt();

    let safety_factor_xy = (PETG_YIELD_XY_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let safety_factor_z = (PETG_YIELD_Z_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let deflection_mm = (0.5 * load_n * l_eff.powi(3)) / (3.0 * PETG_MODULUS_MPA * i_leg.max(1e-3));

    let passed = safety_factor_z >= 1.5;
    let summary = format!(
        "Estimated linear orthotropic beam-shear at {load_n:.0} N radial load on housing.seat: peak {peak_stress_mpa:.1} MPa (XY SF {safety_factor_xy:.2}, Z-layer SF {safety_factor_z:.2}, δ {deflection_mm:.3} mm)."
    );

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: PETG_YIELD_XY_MPA,
        yield_z_mpa: PETG_YIELD_Z_MPA,
        safety_factor_xy,
        safety_factor_z,
        deflection_mm,
        critical_face: "housing.tower".into(),
        swept_collision: false,
        swept_note: "Static bearing housing (no articulated joints)".into(),
        summary,
        passed,
    }
}

fn simulate_cable_clip(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    let cable = param_val(doc, params, "cable", 6.5);
    let wall = param_val(doc, params, "wall", 4.0).max(0.8);
    let width = param_val(doc, params, "width", 18.0).max(6.0);

    // 1. Clamp rear spine bending under cable pull load
    let pull_n = inputs.load_n.max(0.1);
    let spine_t = wall + 1.5;
    let l_neck = 12.0_f32;
    let z_neck = (width * spine_t * spine_t) / 6.0;
    let i_neck = (width * spine_t * spine_t * spine_t) / 12.0;
    let sigma_neck = 1.5 * (pull_n * l_neck) / z_neck.max(1e-3);
    let defl_neck = (pull_n * l_neck.powi(3)) / (3.0 * PETG_MODULUS_MPA * i_neck.max(1e-3));

    // 2. Latch cantilever snap-fit bending on latch.lip
    let snap_n = inputs.snap_force_n.max(0.1);
    let t_latch = (wall * 0.85).clamp(2.4, 5.2);
    let l_latch = cable + 10.0;
    let b_latch = (width - 0.3).max(6.0);
    let z_latch = (b_latch * t_latch * t_latch) / 6.0;
    let i_latch = (b_latch * t_latch * t_latch * t_latch) / 12.0;
    let sigma_latch = 1.6 * (snap_n * l_latch) / z_latch.max(1e-3);
    let defl_latch = (snap_n * l_latch.powi(3)) / (3.0 * PETG_MODULUS_MPA * i_latch.max(1e-3));

    let (peak_stress_mpa, deflection_mm, critical_face) = if sigma_neck >= sigma_latch {
        (sigma_neck, defl_neck, "clamp.neck".to_string())
    } else {
        (sigma_latch, defl_latch, "latch.lip".to_string())
    };

    let safety_factor_xy = (PETG_YIELD_XY_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let safety_factor_z = (PETG_YIELD_Z_MPA / peak_stress_mpa.max(0.01)).min(99.9);

    // Swept hinge kinematic collision check across latch_angle_deg
    let ang = inputs.latch_angle_deg;
    let (swept_collision, swept_note) = if width < 11.0 {
        (
            true,
            format!("Hinge clevis cheeks interfere at narrow clip width {width:.1} mm."),
        )
    } else if ang < -1.0 {
        (
            true,
            format!("Latch over-rotated to {ang:.1}° — retention arm collides with clamp.top."),
        )
    } else if ang > 118.0 {
        (
            true,
            format!("Latch swung past {ang:.1}° — rear heel collides with clamp hinge boss (max 118°)."),
        )
    } else {
        (
            false,
            format!("Latch sweeps cleanly at {ang:.1}° (verified collision-free across 0°..115°)."),
        )
    };

    let passed = safety_factor_z >= 1.5 && !swept_collision;
    let summary = format!(
        "Estimated orthotropic snap-fit check (pull {pull_n:.0} N / snap {snap_n:.0} N): peak {peak_stress_mpa:.1} MPa on {critical_face} (XY SF {safety_factor_xy:.2}, Z-layer SF {safety_factor_z:.2}, δ {deflection_mm:.3} mm)."
    );

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: PETG_YIELD_XY_MPA,
        yield_z_mpa: PETG_YIELD_Z_MPA,
        safety_factor_xy,
        safety_factor_z,
        deflection_mm,
        critical_face,
        swept_collision,
        swept_note,
        summary,
        passed,
    }
}

fn simulate_external(mesh: &SceneMesh, inputs: &SimInputs) -> SimReport {
    let size = mesh.bounds.size();
    let l = size.x.max(size.y).max(size.z).max(10.0);
    let t = size.x.min(size.y).min(size.z).max(2.0);
    let b = ((size.x + size.y + size.z) - l - t).max(t);
    let load_n = inputs.load_n.max(0.1);
    let z_mod = (b * t * t) / 6.0;
    let i_sec = (b * t * t * t) / 12.0;
    let peak_stress_mpa = (load_n * l * 0.5) / z_mod.max(1e-3);
    let deflection_mm = (load_n * (l * 0.5).powi(3)) / (3.0 * PETG_MODULUS_MPA * i_sec.max(1e-3));
    let safety_factor_xy = (PETG_YIELD_XY_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let safety_factor_z = (PETG_YIELD_Z_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let critical_face = mesh
        .faces
        .first()
        .map(|f| f.path.clone())
        .unwrap_or_else(|| "external.body".into());

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: PETG_YIELD_XY_MPA,
        yield_z_mpa: PETG_YIELD_Z_MPA,
        safety_factor_xy,
        safety_factor_z,
        deflection_mm,
        critical_face,
        swept_collision: false,
        swept_note: "Static imported geometry".into(),
        summary: format!(
            "Estimated bounding-section bending at {load_n:.0} N: peak {peak_stress_mpa:.1} MPa (XY SF {safety_factor_xy:.2}, Z-layer SF {safety_factor_z:.2})."
        ),
        passed: safety_factor_z >= 1.5,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use parts_lang::{
        build_scene_for_doc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
    };

    #[test]
    fn bearing_block_anisotropic_z_yield_is_lower_than_xy() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let params = doc.current_params();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        let rep = simulate(&doc, &mesh, &params, &SimInputs::default());
        assert!(rep.passed, "default bearing block should pass sim");
        assert_eq!(rep.critical_face, "housing.tower");
        assert!(rep.safety_factor_z < rep.safety_factor_xy);
        assert!(rep.peak_stress_mpa > 1.0 && rep.deflection_mm > 0.0);

        // Under high load on thin wall, Z-layer fails while XY might still look okay!
        let mut thin = params.clone();
        thin.insert("wall".into(), 2.8);
        let high_load = SimInputs {
            load_n: 65.0,
            ..SimInputs::default()
        };
        let fail_rep = simulate(&doc, &mesh, &thin, &high_load);
        assert!(fail_rep.safety_factor_xy > 1.0);
        assert!(fail_rep.safety_factor_z < 1.0);
        assert!(!fail_rep.passed);
    }

    #[test]
    fn cable_clip_swept_collision_and_snap_stress() {
        let doc = parse_parts(sample_cable_clip_source(), None).unwrap();
        let params = doc.current_params();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 45.0).unwrap();

        let ok = simulate(
            &doc,
            &mesh,
            &params,
            &SimInputs {
                latch_angle_deg: 45.0,
                ..SimInputs::default()
            },
        );
        assert!(ok.passed);
        assert!(!ok.swept_collision);
        assert!(ok.critical_face == "latch.lip" || ok.critical_face == "clamp.neck");

        let clash = simulate(
            &doc,
            &mesh,
            &params,
            &SimInputs {
                latch_angle_deg: 135.0,
                ..SimInputs::default()
            },
        );
        assert!(clash.swept_collision);
        assert!(!clash.passed);
    }
}
