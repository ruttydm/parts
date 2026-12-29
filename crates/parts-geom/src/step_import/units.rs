//! Resolve STEP representation contexts to millimetres and radians.

use super::lexer::{StepEntity, StepVal};
use std::collections::HashMap;
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy)]
pub(super) struct UnitScales {
    pub(super) length_to_mm: f64,
    pub(super) angle_to_rad: f64,
}

impl Default for UnitScales {
    fn default() -> Self {
        Self {
            length_to_mm: 1.0,
            angle_to_rad: 1.0,
        }
    }
}

fn si_prefix_to_mm(prefix: Option<&str>) -> f64 {
    match prefix {
        Some("MILLI") => 1.0,
        None => 1000.0, // SI_UNIT($, .METRE.) => metres -> 1000 mm
        Some("CENTI") => 10.0,
        Some("DECI") => 100.0,
        Some("MICRO") => 0.001,
        Some("NANO") => 1e-6,
        Some("KILO") => 1_000_000.0,
        _ => 1.0,
    }
}

fn resolve_length_unit_to_mm(
    id: usize,
    entities: &HashMap<usize, StepEntity>,
    depth: usize,
) -> Option<f64> {
    if depth > 8 {
        return None;
    }
    let ent = entities.get(&id)?;

    // 1. CONVERSION_BASED_UNIT('INCH', #measure_with_unit)
    if let Some(cbu_args) = ent.sub_args("CONVERSION_BASED_UNIT") {
        let is_length = ent.has_sub("LENGTH_UNIT") || {
            let uname = cbu_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .to_ascii_uppercase();
            matches!(
                uname.as_str(),
                "INCH" | "INCHES" | "IN" | "FOOT" | "FEET" | "FT" | "MIL" | "YARD" | "YD"
            )
        };
        if is_length {
            if let Some(meas_id) = cbu_args.get(1).and_then(StepVal::as_ref)
                && let Some(meas) = entities.get(&meas_id)
                && let Some(margs) = meas
                    .sub_args("LENGTH_MEASURE_WITH_UNIT")
                    .or_else(|| meas.sub_args("MEASURE_WITH_UNIT"))
            {
                let factor = margs.first().and_then(StepVal::as_f64);
                let base_mm = margs
                    .get(1)
                    .and_then(StepVal::as_ref)
                    .and_then(|bid| resolve_length_unit_to_mm(bid, entities, depth + 1))
                    .unwrap_or(1.0);
                if let Some(f) = factor
                    && f > 0.0
                {
                    return Some(f * base_mm);
                }
            }
            let uname = cbu_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .to_ascii_uppercase();
            return match uname.as_str() {
                "INCH" | "INCHES" | "IN" => Some(25.4),
                "FOOT" | "FEET" | "FT" => Some(304.8),
                "MIL" => Some(0.0254),
                "YARD" | "YD" => Some(914.4),
                _ => None,
            };
        }
    }

    // 2. SI_UNIT(prefix, .METRE.)
    if let Some(si_args) = ent.sub_args("SI_UNIT")
        && si_args.get(1).and_then(StepVal::as_enum) == Some("METRE")
    {
        let prefix = si_args.first().and_then(StepVal::as_enum);
        return Some(si_prefix_to_mm(prefix));
    }

    None
}

fn resolve_angle_unit_to_rad(
    id: usize,
    entities: &HashMap<usize, StepEntity>,
    depth: usize,
) -> Option<f64> {
    if depth > 8 {
        return None;
    }
    let ent = entities.get(&id)?;

    if let Some(cbu_args) = ent.sub_args("CONVERSION_BASED_UNIT") {
        let is_angle = ent.has_sub("PLANE_ANGLE_UNIT") || {
            let uname = cbu_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .to_ascii_uppercase();
            matches!(uname.as_str(), "DEGREE" | "DEGREES" | "DEG")
        };
        if is_angle {
            if let Some(meas_id) = cbu_args.get(1).and_then(StepVal::as_ref)
                && let Some(meas) = entities.get(&meas_id)
                && let Some(margs) = meas
                    .sub_args("PLANE_ANGLE_MEASURE_WITH_UNIT")
                    .or_else(|| meas.sub_args("MEASURE_WITH_UNIT"))
            {
                let factor = margs.first().and_then(StepVal::as_f64);
                let base_rad = margs
                    .get(1)
                    .and_then(StepVal::as_ref)
                    .and_then(|bid| resolve_angle_unit_to_rad(bid, entities, depth + 1))
                    .unwrap_or(1.0);
                if let Some(f) = factor
                    && f > 0.0
                {
                    return Some(f * base_rad);
                }
            }
            let uname = cbu_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .to_ascii_uppercase();
            if matches!(uname.as_str(), "DEGREE" | "DEGREES" | "DEG") {
                return Some(PI / 180.0);
            }
        }
    }

    if let Some(si_args) = ent.sub_args("SI_UNIT")
        && si_args.get(1).and_then(StepVal::as_enum) == Some("RADIAN")
    {
        return Some(1.0);
    }

    None
}

pub(super) fn detect_context_units(
    entities: &HashMap<usize, StepEntity>,
    ordered_ids: &[usize],
) -> (HashMap<usize, UnitScales>, UnitScales) {
    let mut ctx_scales: HashMap<usize, UnitScales> = HashMap::new();
    let mut default_scales: Option<UnitScales> = None;

    // 1. Inspect every GLOBAL_UNIT_ASSIGNED_CONTEXT
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let Some(guac) = ent.sub_args("GLOBAL_UNIT_ASSIGNED_CONTEXT") else {
            continue;
        };
        let mut unit_refs = Vec::new();
        for a in guac {
            a.collect_refs(&mut unit_refs);
        }
        let mut len_mm = None;
        let mut ang_rad = None;
        for uid in unit_refs {
            if let Some(s) = resolve_length_unit_to_mm(uid, entities, 0) {
                // Prefer CONVERSION_BASED_UNIT if multiple length units ever appear
                let is_cbu = entities
                    .get(&uid)
                    .is_some_and(|e| e.has_sub("CONVERSION_BASED_UNIT"));
                if len_mm.is_none() || is_cbu {
                    len_mm = Some(s);
                }
            }
            if let Some(a) = resolve_angle_unit_to_rad(uid, entities, 0) {
                let is_cbu = entities
                    .get(&uid)
                    .is_some_and(|e| e.has_sub("CONVERSION_BASED_UNIT"));
                if ang_rad.is_none() || is_cbu {
                    ang_rad = Some(a);
                }
            }
        }
        let sc = UnitScales {
            length_to_mm: len_mm.unwrap_or(1.0),
            angle_to_rad: ang_rad.unwrap_or(1.0),
        };
        ctx_scales.insert(id, sc);
        if default_scales.is_none() {
            default_scales = Some(sc);
        }
    }

    // 2. Fallback when no GLOBAL_UNIT_ASSIGNED_CONTEXT exists: prefer CONVERSION_BASED_UNIT over SI_UNIT
    if default_scales.is_none() {
        let mut conv_len = None;
        let mut si_len = None;
        let mut conv_ang = None;
        for &id in ordered_ids {
            let Some(ent) = entities.get(&id) else {
                continue;
            };
            if ent.has_sub("CONVERSION_BASED_UNIT") {
                if conv_len.is_none()
                    && let Some(s) = resolve_length_unit_to_mm(id, entities, 0)
                {
                    conv_len = Some(s);
                }
                if conv_ang.is_none()
                    && let Some(a) = resolve_angle_unit_to_rad(id, entities, 0)
                {
                    conv_ang = Some(a);
                }
            } else if si_len.is_none()
                && ent.has_sub("SI_UNIT")
                && let Some(s) = resolve_length_unit_to_mm(id, entities, 0)
            {
                si_len = Some(s);
            }
        }
        default_scales = Some(UnitScales {
            length_to_mm: conv_len.or(si_len).unwrap_or(1.0),
            angle_to_rad: conv_ang.unwrap_or(1.0),
        });
    }

    (ctx_scales, default_scales.unwrap_or_default())
}
