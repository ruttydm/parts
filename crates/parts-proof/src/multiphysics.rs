//! Evaluate declarative thermal, magnetic and statistical assembly requirements.

use crate::{
    BoreCalibration, BoreOrientation, CalibrationProfile, CheckItem, DiagnosticCode, EvidenceKind,
    Severity, default_sku_gap_range, match_hardware_bores_1to1, montecarlo_to_check_item,
    param_val, param_val_opt, run_monte_carlo_stackup, stack_from_calibrated_fit,
};
use parts_geom::SceneMesh;
use parts_lang::{PartDoc, hardware::lookup_sku};
use std::collections::BTreeMap;

pub(super) fn evaluate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    cal: &CalibrationProfile,
    cal_label: &str,
    checks: &mut Vec<CheckItem>,
) {
    if !doc.heat_sources.is_empty() {
        evaluate_declarative_thermal(doc, mesh, params, checks);
    }
    if !doc.magnets.is_empty() {
        evaluate_declarative_magnets(doc, params, checks);
    }
    if let Some((req_yield_pct, temp_range_c)) = extract_must_assemble_rule(doc) {
        evaluate_declarative_montecarlo(
            doc,
            mesh,
            cal,
            cal_label,
            req_yield_pct,
            temp_range_c,
            checks,
        );
    }
}

/// Evaluate forced-air or passive thermal budget for a declarative model declaring `heat` sources
/// against every `must keep <face> below <T> C` rule (checking die/SoC and housing wall limits).
fn evaluate_declarative_thermal(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    checks: &mut Vec<CheckItem>,
) {
    let power_w: f32 = doc
        .heat_sources
        .iter()
        .map(|h| h.power_w.max(0.0))
        .sum::<f32>()
        .max(0.1);
    let primary_face = doc
        .heat_sources
        .first()
        .map(|h| h.target_face.clone())
        .unwrap_or_else(|| "pcb.die".into());

    let forced_air = !doc.fans.is_empty();
    let fan_cfm = if forced_air {
        let base_cfm: f32 = doc.fans.iter().map(|f| f.flow_cfm.max(0.0)).sum();
        param_val(doc, params, "fan_cfm", base_cfm).max(0.5)
    } else {
        0.0
    };

    let has_heatsink = mesh.parts.iter().any(|p| {
        let n = p.name.to_ascii_lowercase();
        let m = p.material.to_ascii_lowercase();
        n.contains("heatsink")
            || n.contains("sink")
            || n.contains("fin")
            || m.contains("6061")
            || m.contains("alum")
            || m.contains("copper")
    }) || param_val_opt(doc, params, "fin_count").is_some();

    let fin_count = param_val(doc, params, "fin_count", 6.0).clamp(1.0, 24.0);
    let fin_h_m = param_val(doc, params, "fin_height", 14.0).clamp(4.0, 40.0) * 1e-3;
    let sz = mesh.bounds.size();
    let box_area_m2 = (2.0 * (sz.x * sz.y + sz.y * sz.z + sz.z * sz.x) * 1e-6).clamp(0.0025, 0.25);

    let a_eff = if has_heatsink {
        (0.04 * 0.04 + fin_count * 2.0 * 0.04 * fin_h_m * 0.90).max(box_area_m2 * 0.35)
    } else {
        box_area_m2 * 0.65
    };
    let h_conv = if forced_air {
        (22.0 + 9.5 * fan_cfm).clamp(18.0, 160.0)
    } else {
        12.0_f32
    };
    let r_jc_spread = if has_heatsink { 1.21 } else { 1.85 };
    let r_th = r_jc_spread + 1.0 / (h_conv * a_eff).max(0.04);
    let est_die_c = 25.0 + power_w * r_th;
    let wall_frac = match (forced_air, has_heatsink) {
        (true, true) => 0.18,
        (true, false) => 0.32,
        (false, true) => 0.42,
        (false, false) => 0.55,
    };
    let est_wall_c = (25.0 + (est_die_c - 25.0) * wall_frac).min(est_die_c);

    // Collect explicit `must keep <face> below <T> C` rules (skipping `warp`)
    let mut thermal_rules: Vec<(String, f32)> = Vec::new();
    for rule in &doc.must_rules {
        let t = rule.raw.trim();
        let low = t.to_ascii_lowercase();
        if let Some(rest) = low.strip_prefix("must keep ")
            && let Some((lhs_low, rhs_low)) = rest.split_once(" below ")
        {
            let face_low = lhs_low.trim().trim_matches('"');
            if face_low == "warp" || face_low.is_empty() {
                continue;
            }
            if let Some(tok) = rhs_low.split_whitespace().next()
                && let Ok(limit_c) = tok.parse::<f32>()
                && limit_c.is_finite()
            {
                // Preserve original face casing from `rule.raw`
                let orig_face = t
                    .get("must keep ".len()..)
                    .and_then(|s| s.split_once(" below ").or_else(|| s.split_once(" BELOW ")))
                    .map(|(f, _)| f.trim().trim_matches('"').to_string())
                    .unwrap_or_else(|| face_low.to_string());
                thermal_rules.push((orig_face, limit_c));
            }
        }
    }
    if thermal_rules.is_empty() {
        thermal_rules.push((primary_face.clone(), 75.0));
    }

    let cal_tag = if forced_air {
        "forced-air CHT"
    } else {
        "passive thermal"
    };
    let mode_desc = if forced_air {
        format!("{fan_cfm:.1} CFM forced air (h≈{h_conv:.0} W/m²K)")
    } else {
        format!("passive natural convection (h≈{h_conv:.0} W/m²K)")
    };

    for (face, limit_c) in thermal_rules {
        let fl = face.to_ascii_lowercase();
        let is_source_face = doc
            .heat_sources
            .iter()
            .any(|h| h.target_face.eq_ignore_ascii_case(&face))
            || fl.contains("die")
            || fl.contains("soc")
            || fl.contains("pcb")
            || fl.contains("chip")
            || fl.contains("mosfet")
            || fl.contains("led");
        let is_wall_face = !is_source_face
            && (fl.contains("wall")
                || fl.contains("housing")
                || fl.contains("case")
                || fl.contains("body")
                || fl.contains("shell")
                || fl.contains("lid")
                || fl.contains("outer")
                || fl.ends_with(".front")
                || fl.ends_with(".back")
                || fl.ends_with(".left")
                || fl.ends_with(".right")
                || fl.ends_with(".side"));
        let (est_c, title) = if is_wall_face {
            (est_wall_c, format!("Housing thermal budget ({face})"))
        } else {
            (est_die_c, format!("Thermal budget ({face})"))
        };
        let warn_margin = if is_wall_face { 5.0 } else { 7.0 };
        let sev = if est_c <= limit_c {
            Severity::Pass
        } else if est_c <= limit_c + warn_margin {
            Severity::Warn
        } else {
            Severity::Fail
        };
        checks.push(CheckItem {
            code: DiagnosticCode::Fit,
            severity: sev,
            title,
            face: Some(face.clone()),
            detail: format!(
                "{power_w:.1} W load under {mode_desc}: est. {face} = {est_c:.1} °C (limit < {limit_c:.1} °C)."
            ),
            measured: format!("{est_c:.1} °C"),
            limit: format!("< {limit_c:.1} °C"),
            evidence: EvidenceKind::Calculated,
            calibration: cal_tag.into(),
        });
    }
}

/// Evaluate N35–N52 / Ferrite C8 permanent-magnet axial keeper pull force against
/// `must pull <F> N on <face>` declarations on a declarative model.
fn evaluate_declarative_magnets(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    checks: &mut Vec<CheckItem>,
) {
    let air_gap = param_val(
        doc,
        params,
        "magnet_gap",
        param_val(doc, params, "air_gap", 0.40),
    )
    .max(0.0);

    // Collect explicit `must pull <F> N on <face>` limits
    let mut pull_rules: Vec<(Option<String>, f32)> = Vec::new();
    for rule in &doc.must_rules {
        let low = rule.raw.trim().to_ascii_lowercase();
        if let Some(rest) = low.strip_prefix("must pull ")
            && let Some(tok) = rest.split_whitespace().next()
            && let Ok(f_n) = tok.parse::<f32>()
            && f_n.is_finite()
            && f_n > 0.0
        {
            let face = rule.raw.find(" on ").map(|idx| {
                rule.raw[idx + 4..]
                    .split([',', ' '])
                    .next()
                    .unwrap_or("")
                    .trim()
                    .trim_matches('"')
                    .to_string()
            });
            pull_rules.push((face.filter(|s| !s.is_empty()), f_n));
        }
    }

    for mag in &doc.magnets {
        let up = mag.spec.to_ascii_uppercase();
        let (grade_label, br_t) = if up.contains("N52") {
            ("N52", 1.45_f32)
        } else if up.contains("N48") {
            ("N48", 1.39_f32)
        } else if up.contains("N42") {
            ("N42", 1.31_f32)
        } else if up.contains("N35") {
            ("N35", 1.21_f32)
        } else if up.contains("FERRITE") || up.contains("C8") {
            ("Ferrite C8", 0.39_f32)
        } else {
            ("N52", 1.45_f32)
        };

        let mut d_mm = 6.0_f32;
        let mut t_mm = 3.0_f32;
        for tok in mag.spec.split_whitespace() {
            let low = tok.to_ascii_lowercase();
            if let Some((a, b)) = low.split_once('x').or_else(|| low.split_once('×'))
                && let (Ok(dv), Ok(tv)) = (
                    a.trim_start_matches(['ø', 'Ø', 'd']).parse::<f32>(),
                    b.trim_end_matches("mm").parse::<f32>(),
                )
                && dv > 0.5
                && tv > 0.5
            {
                d_mm = dv;
                t_mm = tv;
                break;
            }
        }

        // Steel-keeper axial pull scaling anchored to the exact Biot-Savart N52 Ø6×3 mm curve
        // (14.48 N contact, 7.56 N @ 0.40 mm), scaling cleanly with Br^2 * area * thickness factor.
        let r_mm = 0.5 * d_mm;
        let geom_factor = (t_mm / (r_mm * r_mm + t_mm * t_mm).sqrt()) / (3.0 / 18.0_f32.sqrt());
        let area_scale = (d_mm / 6.0).powi(2);
        let br_scale = (br_t / 1.45).powi(2);
        let gap_decay = 1.0 / (1.0 + air_gap * (5.76 / d_mm.max(1.0))).powi(2);
        let est_pull_n = 14.48 * br_scale * area_scale * geom_factor * gap_decay;

        let req_pull_n = pull_rules
            .iter()
            .find(|(f, _)| {
                f.as_deref()
                    .is_none_or(|face| face.eq_ignore_ascii_case(&mag.target_face))
            })
            .map(|(_, f)| *f)
            .unwrap_or(2.0);

        let sev = if est_pull_n >= req_pull_n {
            Severity::Pass
        } else if est_pull_n >= req_pull_n * 0.7 {
            Severity::Warn
        } else {
            Severity::Fail
        };

        checks.push(CheckItem {
            code: DiagnosticCode::Fit,
            severity: sev,
            title: format!("{grade_label} magnetic pull ({})", mag.target_face),
            face: Some(mag.target_face.clone()),
            detail: format!(
                "{grade_label} Ø{d_mm:.1}×{t_mm:.1} mm magnet across {air_gap:.2} mm air gap delivers est. {est_pull_n:.2} N keeper pull (limit ≥ {req_pull_n:.1} N)."
            ),
            measured: format!("{est_pull_n:.2} N @ {air_gap:.2} mm"),
            limit: format!("≥ {req_pull_n:.1} N"),
            evidence: EvidenceKind::Calculated,
            calibration: format!("{grade_label} magnetostatics"),
        });
    }
}

/// Parse `must assemble <P>% [across <T_lo>..<T_hi> C]` from a document's `must_rules`.
fn extract_must_assemble_rule(doc: &PartDoc) -> Option<(f64, [f64; 2])> {
    for rule in &doc.must_rules {
        let low = rule.raw.trim().to_ascii_lowercase();
        let Some(rest) = low.strip_prefix("must assemble ") else {
            continue;
        };
        let pct_tok = rest.split_whitespace().next()?;
        let req_pct: f64 = pct_tok.trim_end_matches('%').parse().ok()?;
        if !req_pct.is_finite() || !(0.0..=100.0).contains(&req_pct) {
            continue;
        }
        let temp_range = if let Some((_, tr)) = rest.split_once("across ") {
            if let Some(range_tok) = tr.split_whitespace().next()
                && let Some((a, b)) = range_tok.split_once("..")
                && let (Ok(lo), Ok(hi)) = (a.parse::<f64>(), b.parse::<f64>())
                && lo.is_finite()
                && hi.is_finite()
            {
                [lo.min(hi), lo.max(hi)]
            } else {
                [15.0, 55.0]
            }
        } else {
            [15.0, 55.0]
        };
        return Some((req_pct, temp_range));
    }
    None
}

/// Evaluate a declared `must assemble <P>%` rule via deterministic 1,000-sample Monte Carlo
/// tolerance + thermal CTE stackup simulation on the declarative model's calibrated bores.
fn evaluate_declarative_montecarlo(
    doc: &PartDoc,
    mesh: &SceneMesh,
    cal: &CalibrationProfile,
    cal_label: &str,
    req_yield_pct: f64,
    temp_range_c: [f64; 2],
    checks: &mut Vec<CheckItem>,
) {
    let metrology = match_hardware_bores_1to1(doc, mesh);
    let (stack_name, nom_d, mean_gap, bore_rep, shaft_tol, clearance_band, face) =
        if let Some((m, spec)) = metrology.matches.iter().find_map(|m| {
            lookup_sku(&m.sku)
                .filter(|s| !s.is_insert())
                .map(|s| (m, s))
        }) {
            let bcal = cal
                .bore_calibration_for(m.orientation)
                .unwrap_or_else(|| BoreCalibration::new(cal.xy_hole_shrink_mm, 0.03));
            let od = spec.od_tolerance();
            let gap_band = default_sku_gap_range(spec);
            let printed_nom = f64::from(m.drawn_d_mm - bcal.undersize_mm);
            let mean_g = printed_nom - f64::from(od.nominal);
            let shaft_half = f64::from(od.width() * 0.5).max(0.01);
            (
                format!("{} {} Monte Carlo stackup", doc.title, m.face_path),
                f64::from(od.nominal),
                mean_g,
                f64::from(bcal.repeatability_mm.max(0.015)),
                shaft_half,
                [f64::from(gap_band.0), f64::from(gap_band.1)],
                Some(m.face_path.clone()),
            )
        } else {
            let vcal = cal
                .bore_calibration_for(BoreOrientation::Vertical)
                .unwrap_or_else(|| BoreCalibration::new(cal.xy_hole_shrink_mm, 0.03));
            (
                format!("{} calibrated bore stackup", doc.title),
                3.0,
                3.40 - 3.0 - f64::from(vcal.undersize_mm),
                f64::from(vcal.repeatability_mm.max(0.02)),
                0.07,
                [0.10, 0.65],
                mesh.faces.first().map(|f| f.path.clone()),
            )
        };

    let mut mc_spec = stack_from_calibrated_fit(
        stack_name,
        nom_d,
        mean_gap,
        bore_rep,
        shaft_tol,
        clearance_band,
        temp_range_c,
        1_000,
    );
    mc_spec.required_yield_pct = req_yield_pct;
    let mc_rep = run_monte_carlo_stackup(&mc_spec);
    let mut chk = montecarlo_to_check_item(&mc_rep);
    chk.face = face;
    chk.calibration = cal_label.to_string();
    checks.push(chk);
}
