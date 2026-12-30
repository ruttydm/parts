use super::{Audit, Code, ComplianceSpec, Severity, material};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum TouchDuration {
    OneSecond,
    TenSeconds,
    SixtySeconds,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Touch {
    pub face: String,
    pub temperature_c: f32,
    pub duration: TouchDuration,
    /// External accessibility from the product use case.
    pub reachable: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TouchMeasurement {
    pub touch: Touch,
    pub effusivity: f32,
    pub limit_c: f32,
}

/// Representative bulk k [W/m K], density [kg/m³], specific heat [J/kg K].
/// Returns thermal effusivity [J/(m² K √s)]. No allowance for thin coatings.
pub fn thermal_effusivity(material: &str) -> Option<f32> {
    let m = material.to_ascii_uppercase();
    let has = |words: &[&str]| words.iter().any(|w| m.contains(w));
    let (k, rho, cp): (f32, f32, f32) = if has(&["ALUMIN", "ALUMINI", "6061", "7075", "5052"]) {
        (167., 2700., 896.)
    } else if has(&["STEEL", "304", "316"]) {
        (16., 7950., 500.)
    } else if has(&["COPPER"]) || m == "CU" {
        (390., 8960., 385.)
    } else if has(&["BRASS", "BRONZE"]) {
        (110., 8500., 380.)
    } else if m.contains("PETG") {
        (0.20, 1270., 1200.)
    } else if m.contains("PA12-CF") {
        (0.45, 1100., 1550.)
    } else if has(&["PA12", "NYLON", "PA6"]) {
        (0.23, 1020., 1700.)
    } else if has(&["ABS", "ASA"]) {
        (0.18, 1050., 1500.)
    } else if m.contains("PLA") {
        (0.13, 1240., 1800.)
    } else if m.starts_with("PC") || m.contains("POLYCARBONATE") {
        (0.20, 1200., 1250.)
    } else {
        return None;
    };
    Some((k * rho * cp).sqrt())
}

/// Project screening envelope, not a normative ISO curve. Interpolate between
/// representative polymer and metal limits in log effusivity. Longer contact
/// reduces the insulation benefit. The one-minute anchors are 60 and 51 °C.
pub fn burn_limit_c(material: &str, duration: TouchDuration) -> Option<f32> {
    let b = thermal_effusivity(material)?;
    let fraction = ((b / 550.).ln() / (8000_f32 / 550.).ln()).clamp(0., 1.);
    let (poly, metal) = match duration {
        TouchDuration::OneSecond => (70., 54.),
        TouchDuration::TenSeconds => (65., 52.),
        TouchDuration::SixtySeconds => (60., 51.),
    };
    Some(poly + (metal - poly) * fraction)
}

pub(super) fn run(
    a: &mut Audit<'_>,
    doc: &PartDoc,
    spec: &ComplianceSpec,
    out: &mut Vec<TouchMeasurement>,
) {
    for t in spec.touches.iter().filter(|t| t.reachable) {
        let mut faces = a.mesh.faces.iter().filter(|f| f.path == t.face);
        let Some(face) = faces.next().filter(|_| faces.next().is_none()) else {
            a.unknown(Code::Ref, &t.face, "Missing or ambiguous touch face");
            continue;
        };
        let Some(p) = a.mesh.parts.iter().find(|p| p.part_id == face.part_id) else {
            a.unknown(Code::Ref, &t.face, "Missing part for face");
            continue;
        };
        let m = material(doc, p);
        let Some(limit) = burn_limit_c(m, t.duration).filter(|_| t.temperature_c.is_finite())
        else {
            a.unknown(
                Code::Cal,
                &t.face,
                "Unknown thermal properties or invalid surface temperature",
            );
            continue;
        };
        let b = thermal_effusivity(m).unwrap();
        let hot = t.temperature_c > limit;
        out.push(TouchMeasurement {
            touch: t.clone(),
            effusivity: b,
            limit_c: limit,
        });
        if hot {
            a.mark(p.part_id, Some(face.face_id), 1.);
        }
        a.check(
            Code::BurnRisk,
            if hot { Severity::Fail } else { Severity::Pass },
            &t.face,
            "Touch temperature",
            format!("{:.2} °C, {:?}, b={b:.1}", t.temperature_c, t.duration),
            format!("≤ {limit:.2} °C"),
            format!(
                "{m} bulk estimate. Insulate or guard hot surfaces and verify by contact testing."
            ),
        );
    }
}
