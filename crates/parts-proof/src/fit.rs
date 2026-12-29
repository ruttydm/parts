//! Calibrated hardware fits and model-specific tolerance checks.

use crate::rules::{parse_gap_range, parse_mm_value, strip_call_inner};
use crate::{
    BoreCalibration, BoreOrientation, CalibrationProfile, CheckItem, CncDfmConfig, CncMachineMode,
    CncMaterial, DiagnosticCode, EvidenceKind, Severity, classify_bore_orientation,
    default_sku_gap_range, evaluate_bore_fit, evaluate_cnc_dfm, evaluate_iso286_fit,
    evaluate_pilot_bore_fit, match_hardware_bores_1to1, montecarlo_to_check_item, param_val,
    parse_iso286_fit, run_monte_carlo_stackup, stack_from_calibrated_fit,
};
use parts_geom::{SceneMesh, SurfaceKind};
use parts_lang::hardware::lookup_sku;
use parts_lang::{ModelKind, PartDoc};
use std::collections::{BTreeMap, HashSet};

pub(super) fn evaluate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    cal: &CalibrationProfile,
    cal_label: &str,
    checks: &mut Vec<CheckItem>,
) {
    let mut fit = FitChecks {
        cal,
        cal_label,
        checks,
        missing: HashSet::new(),
    };
    match &doc.model_kind {
        ModelKind::BearingBlock => fit.bearing_block(doc, params),
        ModelKind::CableClip => fit.cable_clip(doc, params),
        ModelKind::ElectronicsEnclosure => fit.enclosure(),
        ModelKind::GearedLatch => fit.geared_latch(doc, mesh, params),
        ModelKind::ServoBracket => fit.servo_bracket(doc, mesh, params),
        ModelKind::ActuatorPod => fit.actuator_pod(doc, params),
        ModelKind::Declarative => fit.declarative(doc, mesh),
        ModelKind::External(_) => {}
    }
}

struct FitChecks<'a> {
    cal: &'a CalibrationProfile,
    cal_label: &'a str,
    checks: &'a mut Vec<CheckItem>,
    missing: HashSet<BoreOrientation>,
}

impl FitChecks<'_> {
    /// Emit one missing-coupon diagnostic per orientation, even for repeated bores.
    fn bore_calibration(
        &mut self,
        orientation: BoreOrientation,
        face: &str,
    ) -> Option<BoreCalibration> {
        let calibration = self.cal.bore_calibration_for(orientation);
        if calibration.is_none() && self.missing.insert(orientation) {
            self.checks.push(CheckItem {
                code: DiagnosticCode::Cal,
                severity: Severity::Fail,
                title: format!("Missing {} bore calibration", orientation.as_str()),
                face: Some(face.to_string()),
                detail: format!(
                    "{} bore `{face}` requires calibrated {} bore measurements; {} bores cannot inherit vertical/other bore calibration.",
                    capitalize_first(orientation.as_str()),
                    orientation.as_str(),
                    orientation.as_str(),
                ),
                measured: format!("no {} coupon data", orientation.as_str()),
                limit: format!("Calibrated {} bore required", orientation.as_str()),
                evidence: EvidenceKind::Measured,
                calibration: self.cal_label.to_owned(),
            });
        }
        calibration
    }

    fn bearing_block(&mut self, doc: &PartDoc, params: &BTreeMap<String, f32>) {
        let bore_d = param_val(doc, params, "bore_d", 22.20);
        let orientation = BoreOrientation::Horizontal;
        if let Some(bcal) = self.bore_calibration(orientation, "housing.seat") {
            let od = lookup_sku("skf/608-2rs")
                .map(|s| s.od_tolerance())
                .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(22.0, 21.991, 22.0));
            let outcome = evaluate_bore_fit(
                "SKF 608-2RS bearing seat",
                orientation,
                bore_d,
                bcal,
                (od.min, od.max),
                (0.04, 0.24),
            );
            self.checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: outcome.severity,
                title: "608-2RS bearing seat fit".into(),
                face: Some("housing.seat".into()),
                detail: outcome.detail,
                measured: format!(
                    "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                    outcome.printed_min_mm,
                    outcome.printed_max_mm,
                    outcome.gap_min_mm,
                    outcome.gap_max_mm
                ),
                limit: "+0.04..+0.24 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: self.cal_label.to_owned(),
            });
        }
    }

    fn cable_clip(&mut self, doc: &PartDoc, params: &BTreeMap<String, f32>) {
        let drawn_pilot = 4.14_f32;
        if let Some(vcal) = self.bore_calibration(BoreOrientation::Vertical, "clamp.insert_bore") {
            let outcome = evaluate_pilot_bore_fit(
                "Ruthex M3×5.7 insert",
                BoreOrientation::Vertical,
                drawn_pilot,
                vcal,
                (3.85, 4.15),
            );
            self.checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: outcome.severity,
                title: "Ruthex M3×5.7 insert pilot bore".into(),
                face: Some("clamp.insert_bore".into()),
                detail: outcome.detail,
                measured: format!(
                    "Ø{:.2}..{:.2} mm printed",
                    outcome.printed_min_mm, outcome.printed_max_mm
                ),
                limit: "Ø3.85..4.15 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: self.cal_label.to_owned(),
            });
        }

        if let Some(hcal) = self.bore_calibration(BoreOrientation::Horizontal, "clamp.hinge_bore") {
            let pin_od = lookup_sku("din912/m3x20")
                .map(|s| s.od_tolerance())
                .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(3.0, 2.86, 3.0));
            let outcome = evaluate_bore_fit(
                "M3 hinge pin bore",
                BoreOrientation::Horizontal,
                3.30,
                hcal,
                (pin_od.min, pin_od.max),
                (0.10, 0.65),
            );
            self.checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: outcome.severity,
                title: "M3 hinge pin bore fit".into(),
                face: Some("clamp.hinge_bore".into()),
                detail: outcome.detail,
                measured: format!(
                    "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                    outcome.printed_min_mm,
                    outcome.printed_max_mm,
                    outcome.gap_min_mm,
                    outcome.gap_max_mm
                ),
                limit: "+0.10..+0.65 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: self.cal_label.to_owned(),
            });
        }

        let cable = param_val(doc, params, "cable", 6.5);
        let cradle_clearance = 0.80 - self.cal.xy_hole_shrink_mm;
        let (cab_sev, cab_detail) = if cable <= 8.5 {
            (
                Severity::Pass,
                format!(
                    "Cable Ø{cable:.1} mm seats cleanly in cradle with +{cradle_clearance:.2} mm printed clearance."
                ),
            )
        } else if cable <= 9.5 {
            (
                Severity::Warn,
                format!(
                    "Cable Ø{cable:.1} mm approaches max 8.5 mm cradle jaw capacity; saddle flank narrows."
                ),
            )
        } else {
            (
                Severity::Fail,
                format!(
                    "Cable Ø{cable:.1} mm exceeds 8.5 mm clip cradle capacity — wall beneath cradle thins excessively."
                ),
            )
        };
        self.checks.push(CheckItem {
            code: DiagnosticCode::Fit,
            severity: cab_sev,
            title: "Cable saddle clearance".into(),
            face: Some("clamp.cradle".into()),
            detail: cab_detail,
            measured: format!("Ø{cable:.1} mm (+{cradle_clearance:.2} mm gap)"),
            limit: "≤ 8.5 mm capacity".into(),
            evidence: EvidenceKind::Measured,
            calibration: self.cal_label.to_owned(),
        });
    }

    fn enclosure(&mut self) {
        if let Some(vcal) = self.bore_calibration(BoreOrientation::Vertical, "body.boss[0]") {
            // 4× Ruthex M3×5.7 heat-set insert bosses: drawn Ø4.14 mm
            let ins_out = evaluate_pilot_bore_fit(
                "4× Ruthex M3×5.7 boss",
                BoreOrientation::Vertical,
                4.14,
                vcal,
                (3.85, 4.15),
            );
            self.checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: ins_out.severity,
                title: "4× Ruthex M3×5.7 boss pilot".into(),
                face: Some("body.boss[0]".into()),
                detail: ins_out.detail,
                measured: format!(
                    "Ø{:.2}..{:.2} mm printed",
                    ins_out.printed_min_mm, ins_out.printed_max_mm
                ),
                limit: "Ø3.85..4.15 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: self.cal_label.to_owned(),
            });

            // 4× DIN 912 M3×10 lid clearance bores: drawn Ø3.40 mm vs M3 shank [2.86, 3.00]
            let m3_od = lookup_sku("din912/m3x10")
                .map(|s| s.od_tolerance())
                .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(3.0, 2.86, 3.0));
            let lid_out = evaluate_bore_fit(
                "4× M3 lid clearance bore",
                BoreOrientation::Vertical,
                3.40,
                vcal,
                (m3_od.min, m3_od.max),
                (0.12, 0.60),
            );
            self.checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: lid_out.severity,
                title: "4× M3 lid clearance bores".into(),
                face: Some("lid.mount[0]".into()),
                detail: lid_out.detail,
                measured: format!(
                    "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                    lid_out.printed_min_mm,
                    lid_out.printed_max_mm,
                    lid_out.gap_min_mm,
                    lid_out.gap_max_mm
                ),
                limit: "+0.12..+0.60 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: self.cal_label.to_owned(),
            });
        }
    }

    fn geared_latch(&mut self, doc: &PartDoc, mesh: &SceneMesh, params: &BTreeMap<String, f32>) {
        let clearance = param_val(doc, params, "clearance", 0.25).clamp(0.12, 0.70);
        let fallback_pin_bore_d = 2.0 * (1.50 + (clearance * 0.65).max(0.14));

        let face_cyl_dia = |path: &str, fallback: f32| -> f32 {
            mesh.face_by_path(path)
                .and_then(|f| match f.kind {
                    SurfaceKind::Cylinder { radius, .. } if radius > 0.1 => Some(2.0 * radius),
                    _ => None,
                })
                .unwrap_or(fallback)
        };

        // 1. Horizontal Ø3×16 DIN 6325 hardened dowel pivot bores (`body.pivot_cam`, `body.pivot_knob`)
        //    Strictly require horizontal bore calibration (never cross-inheriting vertical calibration!).
        if let Some(hcal) = self.bore_calibration(BoreOrientation::Horizontal, "body.pivot_cam") {
            let pin_od = lookup_sku("din6325/d3x16-steel")
                .map(|s| s.od_tolerance())
                .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(3.0, 3.002, 3.008));
            for (face_path, title) in [
                ("body.pivot_cam", "DIN 6325 Ø3 cam pivot bore fit"),
                ("body.pivot_knob", "DIN 6325 Ø3 knob pivot bore fit"),
            ] {
                let drawn_d = face_cyl_dia(face_path, fallback_pin_bore_d);
                let out = evaluate_bore_fit(
                    title,
                    BoreOrientation::Horizontal,
                    drawn_d,
                    hcal,
                    (pin_od.min, pin_od.max),
                    (0.02, 0.40),
                );
                self.checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: out.severity,
                    title: title.into(),
                    face: Some(face_path.into()),
                    detail: out.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        out.printed_min_mm, out.printed_max_mm, out.gap_min_mm, out.gap_max_mm
                    ),
                    limit: "+0.02..+0.40 mm".into(),
                    evidence: EvidenceKind::Measured,
                    calibration: self.cal_label.to_owned(),
                });
            }
        }

        // 2. Vertical DIN 912 M3×10 housing mounting clearance bores (`body.mount_l`, `body.mount_r`)
        //    Strictly require vertical bore calibration.
        if let Some(vcal) = self.bore_calibration(BoreOrientation::Vertical, "body.mount_l") {
            let m3_od = lookup_sku("din912/m3x10")
                .map(|s| s.od_tolerance())
                .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(3.0, 2.86, 3.0));
            let drawn_m3 =
                face_cyl_dia("body.mount_l", 3.40).min(face_cyl_dia("body.mount_r", 3.40));
            let mount_out = evaluate_bore_fit(
                "2× M3 housing mount clearance bores",
                BoreOrientation::Vertical,
                drawn_m3,
                vcal,
                (m3_od.min, m3_od.max),
                (0.12, 0.60),
            );
            self.checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: mount_out.severity,
                title: "2× M3 housing mount clearance bores".into(),
                face: Some("body.mount_l".into()),
                detail: mount_out.detail,
                measured: format!(
                    "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                    mount_out.printed_min_mm,
                    mount_out.printed_max_mm,
                    mount_out.gap_min_mm,
                    mount_out.gap_max_mm
                ),
                limit: "+0.12..+0.60 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: self.cal_label.to_owned(),
            });
        }
    }

    fn servo_bracket(&mut self, doc: &PartDoc, mesh: &SceneMesh, params: &BTreeMap<String, f32>) {
        // 1. Exact ISO 286-1/2 H7/g6 precision bearing bore fit on `cnc_base.bearing_bore`
        let nominal_mm = 20.0_f64;
        let drawn_d = f64::from(param_val(doc, params, "bore_d", 20.0));
        let fit_spec = parse_iso286_fit("H7/g6").expect("valid H7/g6");
        let fit = evaluate_iso286_fit(nominal_mm, &fit_spec).expect("valid Ø20 H7/g6");
        let in_h7 = drawn_d >= fit.hole.min_mm - 1e-4 && drawn_d <= fit.hole.max_mm + 1e-4;
        let hole_dev_um = (drawn_d - nominal_mm) * 1000.0;
        let (fit_sev, fit_detail) = if in_h7 {
            (
                Severity::Pass,
                format!(
                    "Machined bore `cnc_base.bearing_bore` Ø{drawn_d:.3} mm ({hole_dev_um:+.1} µm) satisfies ISO 286 {} [{:.3}..{:.3} mm]; mating {} shaft yields [{:+.0}, {:+.0} µm] {}.",
                    fit.spec.hole,
                    fit.hole.min_mm,
                    fit.hole.max_mm,
                    fit.spec.shaft,
                    fit.min_clearance_um,
                    fit.max_clearance_um,
                    fit.fit_class
                ),
            )
        } else {
            (
                Severity::Fail,
                format!(
                    "Machined bore `cnc_base.bearing_bore` Ø{drawn_d:.3} mm ({hole_dev_um:+.1} µm) violates ISO 286 {} limits [{:.3}..{:.3} mm] (H7/g6 clearance [{:+.0}, {:+.0} µm]).",
                    fit.spec.hole,
                    fit.hole.min_mm,
                    fit.hole.max_mm,
                    fit.min_clearance_um,
                    fit.max_clearance_um
                ),
            )
        };
        self.checks.push(CheckItem {
            code: DiagnosticCode::Fit,
            severity: fit_sev,
            title: "ISO 286 H7/g6 bearing bore fit".into(),
            face: Some("cnc_base.bearing_bore".into()),
            detail: fit_detail,
            measured: format!(
                "Ø{drawn_d:.3} mm ([{:+.0}, {:+.0} µm])",
                fit.min_clearance_um, fit.max_clearance_um
            ),
            limit: format!("Ø{:.3}..{:.3} mm (H7)", fit.hole.min_mm, fit.hole.max_mm),
            evidence: EvidenceKind::Exact,
            calibration: "ISO 286-1/2 · CNC".into(),
        });

        // 2. CNC 3+2 indexed tool-accessibility & internal corner DFM on `cnc_base`
        let cnc_cfg = CncDfmConfig {
            mode: CncMachineMode::Indexed3Plus2,
            material: CncMaterial::Aluminum6061,
            min_tool_diameter_mm: 3.0,
            max_pocket_ld_ratio: 6.0,
            iso286_fits: Vec::new(),
        };
        let cnc_rep = evaluate_cnc_dfm(doc, mesh, &cnc_cfg);
        for chk in cnc_rep.checks {
            if chk.code != DiagnosticCode::Wall && chk.code != DiagnosticCode::Fit {
                self.checks.push(chk);
            }
        }
    }

    fn actuator_pod(&mut self, doc: &PartDoc, params: &BTreeMap<String, f32>) {
        // 1. Calibrated vertical M3 mounting flange bores + N52 Ø6×3 magnet pocket fit
        if let Some(vcal) =
            self.bore_calibration(BoreOrientation::Vertical, "pod_housing.mount[fl]")
        {
            let m3_od = lookup_sku("din912/m3x10")
                .map(|s| s.od_tolerance())
                .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(3.0, 2.86, 3.0));
            let mount_out = evaluate_bore_fit(
                "4× M3 flange clearance bores",
                BoreOrientation::Vertical,
                3.40,
                vcal,
                (m3_od.min, m3_od.max),
                (0.12, 0.60),
            );
            self.checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: mount_out.severity,
                title: "4× M3 flange clearance bores".into(),
                face: Some("pod_housing.mount[fl]".into()),
                detail: mount_out.detail,
                measured: format!(
                    "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                    mount_out.printed_min_mm,
                    mount_out.printed_max_mm,
                    mount_out.gap_min_mm,
                    mount_out.gap_max_mm
                ),
                limit: "+0.12..+0.60 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: self.cal_label.to_owned(),
            });

            let mag_od = lookup_sku("magnet/n52-6x3")
                .map(|s| s.od_tolerance())
                .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(6.0, 5.95, 6.05));
            let mag_out = evaluate_bore_fit(
                "N52 Ø6×3 magnet press pocket",
                BoreOrientation::Vertical,
                6.24,
                vcal,
                (mag_od.min, mag_od.max),
                (0.02, 0.28),
            );
            self.checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: mag_out.severity,
                title: "N52 Ø6×3 magnet pocket fit".into(),
                face: Some("mag_lid.magnet".into()),
                detail: mag_out.detail,
                measured: format!(
                    "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                    mag_out.printed_min_mm,
                    mag_out.printed_max_mm,
                    mag_out.gap_min_mm,
                    mag_out.gap_max_mm
                ),
                limit: "+0.02..+0.28 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: self.cal_label.to_owned(),
            });

            // 2. Deterministic Monte Carlo tolerance + thermal stackup (15..55 C, N=1000)
            let mc_spec = stack_from_calibrated_fit(
                "M3 flange bore stackup (15..55 °C)",
                3.0,
                f64::from(3.40 - 3.0 - vcal.undersize_mm),
                f64::from(vcal.repeatability_mm.max(0.02)),
                0.07,
                [0.10, 0.65],
                [15.0, 55.0],
                1_000,
            );
            let mc_rep = run_monte_carlo_stackup(&mc_spec);
            let mut mc_chk = montecarlo_to_check_item(&mc_rep);
            mc_chk.face = Some("pod_housing.flange".into());
            mc_chk.calibration = self.cal_label.to_owned();
            self.checks.push(mc_chk);
        }

        // 3. Forced-air thermal budget & N52 magnetic latch gap check
        let power_w = doc.heat_sources.first().map(|h| h.power_w).unwrap_or(15.0);
        let cfm = param_val(
            doc,
            params,
            "fan_cfm",
            doc.fans.first().map(|f| f.flow_cfm).unwrap_or(6.5),
        )
        .max(0.5);
        let fin_count = param_val(doc, params, "fin_count", 6.0).clamp(3.0, 12.0);
        let fin_h_m = (param_val(doc, params, "fin_height", 14.0).clamp(6.0, 18.0)) * 1e-3;
        let a_eff = 0.04 * 0.04 + fin_count * 2.0 * 0.04 * fin_h_m * 0.90;
        let h_conv = (22.0 + 9.5 * cfm).clamp(18.0, 160.0);
        let r_th = 1.21 + 1.0 / (h_conv * a_eff).max(0.05);
        let est_soc_c = 25.0 + power_w * r_th;
        let thermal_sev = if est_soc_c <= 75.0 {
            Severity::Pass
        } else if est_soc_c <= 82.0 {
            Severity::Warn
        } else {
            Severity::Fail
        };
        self.checks.push(CheckItem {
            code: DiagnosticCode::Fit,
            severity: thermal_sev,
            title: "Forced-air SoC thermal budget".into(),
            face: Some("pcb_soc.die".into()),
            detail: format!(
                "15 W SoC die under {cfm:.1} CFM 4010 forced air ({fin_count:.0}× 6061-T6 fins, h≈{h_conv:.0} W/m²K): est. junction {est_soc_c:.1} °C (limit < 75 °C)."
            ),
            measured: format!("{est_soc_c:.1} °C"),
            limit: "< 75.0 °C".into(),
            evidence: EvidenceKind::Calculated,
            calibration: "forced-air CHT".into(),
        });

        let mag_gap = param_val(doc, params, "magnet_gap", 0.40).max(0.0);
        // Axial pull scaling calibrated to Biot-Savart / steel-keeper N52 Ø6×3 mm curve (14.48 N contact, 7.56 N @ 0.40 mm)
        let est_pull_n = 14.48 / (1.0 + mag_gap * 0.96).powi(2);
        let mag_sev = if est_pull_n >= 2.0 {
            Severity::Pass
        } else if est_pull_n >= 1.4 {
            Severity::Warn
        } else {
            Severity::Fail
        };
        self.checks.push(CheckItem {
            code: DiagnosticCode::Fit,
            severity: mag_sev,
            title: "N52 magnetic lid latch pull".into(),
            face: Some("mag_lid.magnet".into()),
            detail: format!(
                "N52 Ø6×3 mm magnet across {mag_gap:.2} mm air gap delivers est. {est_pull_n:.2} N keeper pull (limit ≥ 2.0 N)."
            ),
            measured: format!("{est_pull_n:.2} N @ {mag_gap:.2} mm"),
            limit: "≥ 2.0 N".into(),
            evidence: EvidenceKind::Calculated,
            calibration: "N52 magnetostatics".into(),
        });
    }

    /// Evaluate explicit `fit(<buy_or_dia> in <face>[, gap: min..max mm])` rules AND 1-to-1
    /// cylindrical bore metrology on `Declarative` models using orientation-specific worst-case
    /// interval arithmetic (never cross-inheriting vertical calibration onto horizontal bores).
    fn declarative(&mut self, doc: &PartDoc, mesh: &SceneMesh) {
        let mut explicitly_checked_faces: HashSet<u32> = HashSet::new();

        // 1. Explicit `must fit(...)` rules
        for rule in &doc.must_rules {
            let Some(expr) = rule.raw.trim().strip_prefix("must ") else {
                continue;
            };
            let Some(inner) = strip_call_inner(expr.trim(), "fit") else {
                continue;
            };
            let Some((lhs, rhs)) = inner.split_once(" in ") else {
                continue;
            };
            let target_item = lhs.trim();
            let (face_part, gap_part) = rhs.split_once(',').unwrap_or((rhs, ""));
            let face_sel = face_part.trim().trim_matches('"');

            let Some(face_meta) = mesh.face_by_path(face_sel) else {
                // Already flagged as `#REF!` above
                continue;
            };

            let (drawn_d, axis) = match face_meta.kind {
                SurfaceKind::Cylinder { radius, axis } => (2.0 * radius, axis),
                _ => continue,
            };
            explicitly_checked_faces.insert(face_meta.face_id);
            let orientation = classify_bore_orientation(axis);

            let Some(bore_cal) = self.bore_calibration(orientation, face_sel) else {
                continue;
            };

            let explicit_gap = parse_gap_range(gap_part);

            // Determine nominal mating tolerance from bought SKU or literal length
            if let Some(buy) = doc.bought.iter().find(|b| b.name == target_item)
                && let Some(spec) = lookup_sku(&buy.sku)
            {
                if spec.is_insert() {
                    let rec = spec.fdm_bore_mating().recommended_bore_mm;
                    let outcome = evaluate_pilot_bore_fit(
                        spec.label,
                        orientation,
                        drawn_d,
                        bore_cal,
                        (rec.min, rec.max),
                    );
                    self.checks.push(CheckItem {
                        code: DiagnosticCode::Fit,
                        severity: outcome.severity,
                        title: format!("{} pilot fit", spec.label),
                        face: Some(face_sel.to_string()),
                        detail: outcome.detail,
                        measured: format!(
                            "Ø{:.2}..{:.2} mm printed",
                            outcome.printed_min_mm, outcome.printed_max_mm
                        ),
                        limit: format!("Ø{:.2}..{:.2} mm", rec.min, rec.max),
                        evidence: EvidenceKind::Measured,
                        calibration: self.cal_label.to_owned(),
                    });
                } else {
                    let od = spec.od_tolerance();
                    let target_gap = explicit_gap.unwrap_or_else(|| default_sku_gap_range(spec));
                    let outcome = evaluate_bore_fit(
                        spec.label,
                        orientation,
                        drawn_d,
                        bore_cal,
                        (od.min, od.max),
                        target_gap,
                    );
                    self.checks.push(CheckItem {
                        code: DiagnosticCode::Fit,
                        severity: outcome.severity,
                        title: format!("{} clearance fit", spec.label),
                        face: Some(face_sel.to_string()),
                        detail: outcome.detail,
                        measured: format!(
                            "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                            outcome.printed_min_mm,
                            outcome.printed_max_mm,
                            outcome.gap_min_mm,
                            outcome.gap_max_mm
                        ),
                        limit: format!("{:+.2}..{:+.2} mm", target_gap.0, target_gap.1),
                        evidence: EvidenceKind::Measured,
                        calibration: self.cal_label.to_owned(),
                    });
                }
            } else if let Some(nom_d) = parse_mm_value(target_item) {
                let target_gap = explicit_gap.unwrap_or((0.04, 0.35));
                let outcome = evaluate_bore_fit(
                    face_sel,
                    orientation,
                    drawn_d,
                    bore_cal,
                    (nom_d, nom_d),
                    target_gap,
                );
                self.checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: outcome.severity,
                    title: format!("Calibrated bore fit on {face_sel}"),
                    face: Some(face_sel.to_string()),
                    detail: outcome.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        outcome.printed_min_mm,
                        outcome.printed_max_mm,
                        outcome.gap_min_mm,
                        outcome.gap_max_mm
                    ),
                    limit: format!("{:+.2}..{:+.2} mm", target_gap.0, target_gap.1),
                    evidence: EvidenceKind::Measured,
                    calibration: self.cal_label.to_owned(),
                });
            }
        }

        // 2. 1-to-1 Cylindrical Bore Metrology across all declared `buy` hardware SKUs
        if !doc.bought.is_empty() {
            let metrology = match_hardware_bores_1to1(doc, mesh);

            for (buy_name, sku, missing_qty) in &metrology.unmatched_requirements {
                self.checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: Severity::Fail,
                    title: format!("1-to-1 bore metrology ({buy_name})"),
                    face: None,
                    detail: format!(
                        "1-to-1 bore metrology failed: `buy {buy_name}` ({sku}) is missing {missing_qty} unique printed cylindrical bore(s) — a single bore cannot satisfy multiple hardware components."
                    ),
                    measured: format!("{missing_qty} unmatched hardware instance(s)"),
                    limit: "1 unique bore per hardware instance".into(),
                    evidence: EvidenceKind::Exact,
                    calibration: self.cal_label.to_owned(),
                });
            }

            for m in &metrology.matches {
                if explicitly_checked_faces.contains(&m.face_id) {
                    continue;
                }
                let Some(spec) = lookup_sku(&m.sku) else {
                    continue;
                };
                let Some(bore_cal) = self.cal.bore_calibration_for(m.orientation) else {
                    if self.missing.insert(m.orientation) {
                        self.checks.push(CheckItem {
                            code: DiagnosticCode::Cal,
                            severity: Severity::Fail,
                            title: format!("Missing {} bore calibration", m.orientation.as_str()),
                            face: Some(m.face_path.clone()),
                            detail: format!(
                                "{} bore `{}` for `{}` ({}) requires calibrated {} bore measurements; {} bores cannot inherit vertical/other bore calibration.",
                                capitalize_first(m.orientation.as_str()),
                                m.face_path,
                                m.buy_name,
                                m.sku,
                                m.orientation.as_str(),
                                m.orientation.as_str(),
                            ),
                            measured: format!("no {} coupon data", m.orientation.as_str()),
                            limit: format!("Calibrated {} bore required", m.orientation.as_str()),
                            evidence: EvidenceKind::Measured,
                            calibration: self.cal_label.to_owned(),
                        });
                    }
                    continue;
                };

                if spec.is_insert() {
                    let rec = spec.fdm_bore_mating().recommended_bore_mm;
                    let outcome = evaluate_pilot_bore_fit(
                        spec.label,
                        m.orientation,
                        m.drawn_d_mm,
                        bore_cal,
                        (rec.min, rec.max),
                    );
                    self.checks.push(CheckItem {
                        code: DiagnosticCode::Fit,
                        severity: outcome.severity,
                        title: format!("{} pilot fit ({})", spec.label, m.face_path),
                        face: Some(m.face_path.clone()),
                        detail: outcome.detail,
                        measured: format!(
                            "Ø{:.2}..{:.2} mm printed",
                            outcome.printed_min_mm, outcome.printed_max_mm
                        ),
                        limit: format!("Ø{:.2}..{:.2} mm", rec.min, rec.max),
                        evidence: EvidenceKind::Measured,
                        calibration: self.cal_label.to_owned(),
                    });
                } else {
                    let od = spec.od_tolerance();
                    let target_gap = default_sku_gap_range(spec);
                    let outcome = evaluate_bore_fit(
                        spec.label,
                        m.orientation,
                        m.drawn_d_mm,
                        bore_cal,
                        (od.min, od.max),
                        target_gap,
                    );
                    self.checks.push(CheckItem {
                        code: DiagnosticCode::Fit,
                        severity: outcome.severity,
                        title: format!("{} fit ({})", spec.label, m.face_path),
                        face: Some(m.face_path.clone()),
                        detail: outcome.detail,
                        measured: format!(
                            "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                            outcome.printed_min_mm,
                            outcome.printed_max_mm,
                            outcome.gap_min_mm,
                            outcome.gap_max_mm
                        ),
                        limit: format!("{:+.2}..{:+.2} mm", target_gap.0, target_gap.1),
                        evidence: EvidenceKind::Measured,
                        calibration: self.cal_label.to_owned(),
                    });
                }
            }
        }
    }
}

fn capitalize_first(s: &str) -> String {
    let mut chars = s.chars();
    match chars.next() {
        Some(c) => c.to_uppercase().collect::<String>() + chars.as_str(),
        None => String::new(),
    }
}
