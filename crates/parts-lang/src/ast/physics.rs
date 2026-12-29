//! Parse thermal, fan, magnet and motor declarations with their dimensional constraints.

use super::syntax::parse_quoted_or_raw;
use super::types::{FanDecl, HeatDecl, MagnetDecl, MotorDecl};
use crate::units::UnitEnv;

pub(super) fn parse_heat_decl(rest: &str, raw: &str, line: usize) -> Result<HeatDecl, String> {
    // Form: `heat 15 W on pcb_soc.die` (also accepts `mW`, `kW`, `at`, `in`)
    let (power_part, target_part) = rest
        .split_once(" on ")
        .or_else(|| rest.split_once(" in "))
        .or_else(|| rest.split_once(" at "))
        .ok_or_else(|| {
            format!("line {line}: expected `heat <power> W on <face>`, found `{raw}`")
        })?;
    let toks: Vec<&str> = power_part.split_whitespace().collect();
    if toks.is_empty() {
        return Err(format!("line {line}: missing power in `{raw}`"));
    }
    let (num_s, unit_s) = if toks.len() >= 2 {
        (toks[0], toks[1])
    } else if let Some(n) = toks[0].strip_suffix("mW") {
        (n, "mW")
    } else if let Some(n) = toks[0].strip_suffix("kW") {
        (n, "kW")
    } else if let Some(n) = toks[0].strip_suffix('W') {
        (n, "W")
    } else {
        return Err(format!(
            "#UNIT! line {line}: missing power unit (`W`) in `{raw}`"
        ));
    };
    let val: f32 = num_s
        .parse()
        .map_err(|_| format!("line {line}: invalid power `{num_s}` in `{raw}`"))?;
    let scale = match unit_s {
        "W" => 1.0,
        "mW" => 0.001,
        "kW" => 1000.0,
        other => {
            return Err(format!(
                "#UNIT! line {line}: unsupported heat power unit `{other}` in `{raw}` (use W, mW, kW)"
            ));
        }
    };
    let target_face = parse_quoted_or_raw(target_part.split(',').next().unwrap_or("").trim());
    if target_face.is_empty() {
        return Err(format!("line {line}: missing target face in `{raw}`"));
    }
    Ok(HeatDecl {
        power_w: val * scale,
        target_face,
        raw: raw.to_string(),
        line,
    })
}

pub(super) fn parse_fan_decl(
    rest: &str,
    raw: &str,
    line: usize,
    env: &UnitEnv,
) -> Result<FanDecl, String> {
    // Form: `fan 4010 on pod_housing.intake, flow: 6.5 cfm`
    let (spec_part, after_on) = rest
        .split_once(" on ")
        .or_else(|| rest.split_once(" in "))
        .ok_or_else(|| {
            format!("line {line}: expected `fan <spec> on <face>, flow: <val> cfm`, found `{raw}`")
        })?;
    let spec = parse_quoted_or_raw(spec_part.trim());
    let (face_part, meta_part) = after_on.split_once(',').unwrap_or((after_on, ""));
    let target_face = parse_quoted_or_raw(face_part.trim());
    let mut flow_cfm = 6.5_f32;
    if !meta_part.trim().is_empty() {
        for clause in meta_part.split(',') {
            let c = clause.trim();
            if let Some(val_str) = c
                .strip_prefix("flow:")
                .or_else(|| c.strip_prefix("airflow:"))
            {
                let v = val_str.trim();
                let toks: Vec<&str> = v.split_whitespace().collect();
                if let Some(first) = toks.first() {
                    if let Ok(n) = first.parse::<f32>() {
                        flow_cfm = n;
                    } else if let Ok(q) = env.lookup_var(first, line) {
                        flow_cfm = q.value;
                    } else {
                        return Err(format!("line {line}: invalid fan flow `{v}` in `{raw}`"));
                    }
                }
            }
        }
    }
    Ok(FanDecl {
        spec,
        target_face,
        flow_cfm,
        raw: raw.to_string(),
        line,
    })
}

pub(super) fn parse_magnet_decl(rest: &str, raw: &str, line: usize) -> Result<MagnetDecl, String> {
    // Form: `magnet "N52 6x3" in mag_lid.magnet`
    let (spec_part, target_part) = rest
        .split_once(" in ")
        .or_else(|| rest.split_once(" on "))
        .ok_or_else(|| {
            format!("line {line}: expected `magnet \"<spec>\" in <face>`, found `{raw}`")
        })?;
    let spec = parse_quoted_or_raw(spec_part.trim());
    let target_face = parse_quoted_or_raw(target_part.split(',').next().unwrap_or("").trim());
    if spec.is_empty() || target_face.is_empty() {
        return Err(format!(
            "line {line}: incomplete magnet declaration `{raw}`"
        ));
    }
    Ok(MagnetDecl {
        spec,
        target_face,
        raw: raw.to_string(),
        line,
    })
}

pub(super) fn parse_motor_decl(
    rest: &str,
    raw: &str,
    line: usize,
    env: &UnitEnv,
) -> Result<MotorDecl, String> {
    // Form: `motor "NEMA17-42mm" on pod_housing.flange, torque: 0.45 N*m`
    let (spec_part, after_on) = rest
        .split_once(" on ")
        .or_else(|| rest.split_once(" in "))
        .ok_or_else(|| {
            format!(
                "line {line}: expected `motor \"<spec>\" on <face>, torque: <val> N*m`, found `{raw}`"
            )
        })?;
    let spec = parse_quoted_or_raw(spec_part.trim());
    let (face_part, meta_part) = after_on.split_once(',').unwrap_or((after_on, ""));
    let target_face = parse_quoted_or_raw(face_part.trim());
    let mut torque_nm = 0.45_f32;
    if !meta_part.trim().is_empty() {
        for clause in meta_part.split(',') {
            let c = clause.trim();
            if let Some(val_str) = c.strip_prefix("torque:") {
                let v = val_str.trim();
                let toks: Vec<&str> = v.split_whitespace().collect();
                if let Some(first) = toks.first() {
                    if let Ok(n) = first.parse::<f32>() {
                        let unit = toks.get(1).copied().unwrap_or("N*m");
                        let scale = if unit.eq_ignore_ascii_case("Nmm")
                            || unit.eq_ignore_ascii_case("N*mm")
                        {
                            0.001
                        } else {
                            1.0
                        };
                        torque_nm = n * scale;
                    } else if let Ok(q) = env.lookup_var(first, line) {
                        torque_nm = q.value;
                    } else {
                        return Err(format!(
                            "line {line}: invalid motor torque `{v}` in `{raw}`"
                        ));
                    }
                }
            }
        }
    }
    Ok(MotorDecl {
        spec,
        target_face,
        torque_nm,
        raw: raw.to_string(),
        line,
    })
}
