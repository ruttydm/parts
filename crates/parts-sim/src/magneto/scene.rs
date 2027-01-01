//! Reduced-order screening for a dominant magnetic assembly. SceneMesh
//! carries geometry and part names but no winding topology or drive data.
use super::{
    COPPER_S_M, Coil, EddyPlate, MagneticMaterial, biot_savart_t, c_core_mesh, check_eddy_heat,
    hoop_stress_pa, magnetic_pressure_pa, solve_magnetostatic,
};
use crate::magnetics::{CylinderMagnet, MagnetGrade, axial_b_field_tesla};
use parts_geom::SceneMesh;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct MagnetoSpec {
    /// Linked current per TF pack or across the motor magnetic circuit.
    pub ampere_turns: f64,
    pub tf_count: usize,
    pub winding_thickness_m: f64,
    /// Reference field for a winding or permanent magnet with no steel knee.
    pub field_limit_t: f64,
    pub core: MagneticMaterial,
    pub gap_m: f64,
    /// AC component as a fraction of peak field.
    pub ripple_fraction: f64,
    pub frequency_hz: f64,
    /// Effective isolated conductor thickness for harmonic diffusion.
    pub sheet_m: f64,
    pub thermal_k_w: f64,
    pub rise_limit_k: f64,
}

impl Default for MagnetoSpec {
    fn default() -> Self {
        Self {
            ampere_turns: 1000.,
            tf_count: 8,
            winding_thickness_m: 0.011,
            field_limit_t: 12.,
            core: MagneticMaterial::SiliconSteelM19,
            gap_m: 0.0004,
            ripple_fraction: 0.05,
            frequency_hz: 50.,
            sheet_m: 0.00035,
            thermal_k_w: 2.,
            rise_limit_k: 60.,
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MagnetoReport {
    pub model: String,
    pub peak_b_t: f64,
    pub magnetic_pressure_pa: f64,
    pub hoop_stress_pa: f64,
    pub eddy_power_w: f64,
    pub temperature_rise_k: f64,
    pub vertex_risk_01: Vec<f32>,
    pub diagnostics: Vec<String>,
}

/// Select the TF packs, a motor rotor/core, or an N52 lid magnet, in that
/// order. Other parts are outside the field model and receive -1. The TF
/// model samples a midplane bore field at each winding vertex's azimuth,
/// away from singular filaments. The motor uses a gapped annulus with the
/// specified effective return steel and the rotor's measured outer radius.
/// Thermal screening uses the peak ripple uniformly over the selected volume.
pub fn analyze_nonlinear_magnetics(mesh: &SceneMesh, spec: &MagnetoSpec) -> MagnetoReport {
    let mut report = MagnetoReport {
        vertex_risk_01: vec![-1.; mesh.vertices.len()],
        ..Default::default()
    };
    if let Err(message) = analyze(mesh, spec, &mut report) {
        report.diagnostics.push(format!("#APPROX! {message}"));
    }
    report
}

fn analyze(
    mesh: &SceneMesh,
    spec: &MagnetoSpec,
    out: &mut MagnetoReport,
) -> Result<(), &'static str> {
    if ![
        spec.winding_thickness_m,
        spec.field_limit_t,
        spec.gap_m,
        spec.sheet_m,
        spec.thermal_k_w,
        spec.rise_limit_k,
    ]
    .iter()
    .all(|x| x.is_finite() && *x > 0.)
        || ![spec.ampere_turns, spec.frequency_hz, spec.ripple_fraction]
            .iter()
            .all(|x| x.is_finite())
        || spec.frequency_hz < 0.
        || spec.ripple_fraction < 0.
    {
        return Err("invalid excitation, geometry or thermal parameters");
    }
    let name = ["tf_pack", "rotor", "stator", "core", "keeper", "lid_magnet"]
        .into_iter()
        .find(|key| mesh.parts.iter().any(|p| p.name.starts_with(key)))
        .ok_or("no supported magnetic assembly")?;
    let parts: Vec<_> = mesh
        .parts
        .iter()
        .filter(|p| p.name.starts_with(name))
        .collect();
    let ids: BTreeSet<_> = parts.iter().map(|p| p.part_id).collect();
    let volume_m3 = parts
        .iter()
        .map(|p| f64::from(p.volume_mm3) * 1e-9)
        .sum::<f64>();
    let mut points = Vec::new();
    let mut r_min = f64::INFINITY;
    let mut r_max = 0_f64;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for (i, v) in mesh.vertices.iter().enumerate() {
        if ids.contains(&v.part_id) {
            let [x, y, z] = v.pos.map(|x| f64::from(x) * 0.001);
            if ![x, y, z].iter().all(|u| u.is_finite()) {
                return Err("invalid magnetic vertex");
            }
            let r = x.hypot(y);
            r_min = r_min.min(r);
            r_max = r_max.max(r);
            z_min = z_min.min(z);
            z_max = z_max.max(z);
            points.push((i, x, y, r));
        }
    }
    if points.is_empty() || !volume_m3.is_finite() || volume_m3 <= 0. {
        return Err("missing magnetic volume or vertices");
    }
    let mut limit = spec.field_limit_t;
    let mut conductivity = COPPER_S_M;
    let mut mu_r = 1.;
    let mut fields = Vec::with_capacity(points.len());
    if name == "tf_pack" {
        out.model = "D-coil midplane bore".into();
        let major = (r_min + r_max) * 0.5;
        let width = (r_max - r_min - spec.winding_thickness_m) * 0.5;
        let height = (z_max - z_min - spec.winding_thickness_m) * 0.5;
        if width <= 0. || height <= 0. || spec.tf_count == 0 || spec.tf_count > 4096 {
            return Err("invalid TF pack geometry or coil count");
        }
        let coils = Coil::toroidal(
            major,
            width,
            height,
            spec.tf_count,
            spec.ampere_turns,
            96,
            true,
        );
        for &(i, x, y, r) in &points {
            if r == 0. {
                return Err("TF winding crosses the machine axis");
            }
            // Limit sampling to the central half of the bore diameter.
            let probe = r.clamp(major - 0.5 * width, major + 0.5 * width);
            let [bx, by, bz] = biot_savart_t(&coils, [probe * x / r, probe * y / r, 0.])?;
            fields.push((i, bx.hypot(by).hypot(bz)));
        }
        out.peak_b_t = fields.iter().map(|&(_, b)| b).fold(0., f64::max);
        out.hoop_stress_pa = hoop_stress_pa(out.peak_b_t, major, spec.winding_thickness_m);
    } else if name == "lid_magnet" {
        out.model = "N52 axial gap".into();
        let size = parts[0].bounds.size();
        let cylinder =
            CylinderMagnet::axial_z(MagnetGrade::N52, f64::from(size.x), f64::from(size.z));
        out.peak_b_t = axial_b_field_tesla(&cylinder, 1000. * spec.gap_m);
        conductivity = 0.67e6;
        fields.extend(points.iter().map(|p| (p.0, out.peak_b_t)));
    } else {
        out.model = "equivalent gapped motor core".into();
        let radius = (r_min + r_max) * 0.5;
        let width = (r_max - r_min).min(radius * 0.25);
        let mesh = c_core_mesh(
            spec.core,
            radius,
            width,
            spec.gap_m,
            spec.ampere_turns,
            48,
            3,
        )?;
        let solution = solve_magnetostatic(&mesh)?;
        out.peak_b_t = solution.peak_b_t;
        out.diagnostics = solution.diagnostics;
        limit = spec.core.properties().0.unwrap_or(limit);
        if parts[0].material.to_ascii_lowercase().contains("aluminum") {
            conductivity = 2.5e7;
        } else {
            conductivity = 2.0e6;
            mu_r = spec.core.properties().1;
        }
        fields.extend(points.iter().map(|p| (p.0, out.peak_b_t)));
    }
    out.magnetic_pressure_pa = magnetic_pressure_pa(out.peak_b_t);
    let plate = EddyPlate {
        thickness_m: spec.sheet_m,
        volume_m3,
        conductivity_s_m: conductivity,
        mu_r,
    };
    out.eddy_power_w = plate.joule_w(spec.frequency_hz, out.peak_b_t * spec.ripple_fraction);
    let heat = check_eddy_heat(out.eddy_power_w, spec.thermal_k_w, spec.rise_limit_k);
    if ![
        out.peak_b_t,
        out.magnetic_pressure_pa,
        out.hoop_stress_pa,
        out.eddy_power_w,
        heat.rise_k,
    ]
    .iter()
    .all(|v| v.is_finite())
    {
        return Err("non-finite magnetic response");
    }
    out.temperature_rise_k = heat.rise_k;
    out.diagnostics.extend(heat.diagnostics);
    for (i, b) in fields {
        out.vertex_risk_01[i] = (b / limit)
            .max(heat.rise_k / spec.rise_limit_k)
            .clamp(0., 1.) as f32;
    }
    Ok(())
}
