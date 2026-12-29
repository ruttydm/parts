#![forbid(unsafe_code)]

//! Closed-loop spool strength calibration (`GIN-5846`).
//!
//! Generates compact 10-minute exact analytic B-rep 3-point bend calibration coupons
//! (`xy_bar` flat-printed for in-plane strength, `z_bar` upright-printed with a wide
//! detachable brim foot for Z-interlayer break strength), fits exact 3-point flexural
//! mechanics (`yield_xy_mpa`, `yield_z_mpa`, `e_xy_mpa`, `e_z_mpa`, anisotropy ratio),
//! flags under-extrusion / low-temperature layer delamination (`z/xy < 0.35`), and
//! persists calibrated spool profiles in clean human-readable TOML.

use crate::{CheckItem, DiagnosticCode, EvidenceKind, Severity};
use parts_geom::{BRepSolid, PartKind, Profile2D, SceneMesh, Vec2, Vec3, ops};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::path::Path;

/// Minimum healthy Z-interlayer to XY in-plane strength ratio (`yield_z / yield_xy`).
/// Values below `0.35` flag probable under-extrusion, wet filament, or insufficient nozzle temp.
pub const MIN_HEALTHY_ANISOTROPY_RATIO: f64 = 0.35;

/// Geometric dimensions of the compact 10-minute 3-point bending strength coupon pair.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StrengthCouponSpec {
    /// Distance between lower support anvils in mm (default: `40.0`).
    pub span_mm: f64,
    /// Bar cross-section width `b` in mm (default: `10.0`).
    pub width_mm: f64,
    /// Bar cross-section thickness `h` in the bending direction in mm (default: `4.0`).
    pub thickness_mm: f64,
    /// Overall bar length `L > span_mm` in mm (default: `52.0`).
    pub total_length_mm: f64,
}

impl Default for StrengthCouponSpec {
    fn default() -> Self {
        Self {
            span_mm: 40.0,
            width_mm: 10.0,
            thickness_mm: 4.0,
            total_length_mm: 52.0,
        }
    }
}

impl StrengthCouponSpec {
    /// Validate coupon geometry for physical 3-point bending mechanics and manufacturability.
    pub fn validate(&self) -> Result<(), String> {
        if !self.span_mm.is_finite() || self.span_mm <= 4.0 {
            return Err(format!(
                "strength coupon span_mm ({}) must be finite and > 4.0 mm",
                self.span_mm
            ));
        }
        if !self.width_mm.is_finite() || self.width_mm < 2.0 {
            return Err(format!(
                "strength coupon width_mm ({}) must be finite and >= 2.0 mm",
                self.width_mm
            ));
        }
        if !self.thickness_mm.is_finite() || self.thickness_mm < 1.0 {
            return Err(format!(
                "strength coupon thickness_mm ({}) must be finite and >= 1.0 mm",
                self.thickness_mm
            ));
        }
        if !self.total_length_mm.is_finite() || self.total_length_mm <= self.span_mm + 2.0 {
            return Err(format!(
                "strength coupon total_length_mm ({}) must exceed span_mm ({}) by at least 2.0 mm",
                self.total_length_mm, self.span_mm
            ));
        }
        Ok(())
    }
}

/// Raw physical measurements from breaking one flat (`xy_bar`) and one upright (`z_bar`) coupon.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpoolStrengthMeasurement {
    pub printer: String,
    pub material: String,
    pub spool_id: String,
    pub nozzle_mm: f64,
    pub layer_mm: f64,
    pub temp_c: f64,
    pub measured_date: String,
    /// Peak 3-point bend break force of the flat-printed `xy_bar` in Newtons.
    pub xy_break_n: f64,
    /// Peak 3-point bend break force of the upright-printed `z_bar` in Newtons.
    pub z_break_n: f64,
    /// Optional midspan deflection at `xy_break_n` (or linear elastic load point) in mm.
    pub xy_deflection_mm: Option<f64>,
    /// Optional midspan deflection at `z_break_n` (or linear elastic load point) in mm.
    pub z_deflection_mm: Option<f64>,
    pub coupon: StrengthCouponSpec,
}

/// Fitted orthotropic strength & stiffness calibration derived from physical spool coupons.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpoolStrengthCalibration {
    pub coupon_id: String,
    pub printer: String,
    pub material: String,
    pub spool_id: String,
    pub nozzle_mm: f64,
    pub layer_mm: f64,
    pub temp_c: f64,
    pub measured_date: String,
    pub coupon: StrengthCouponSpec,
    pub xy_break_n: f64,
    pub z_break_n: f64,
    pub xy_deflection_mm: Option<f64>,
    pub z_deflection_mm: Option<f64>,
    /// Exact 3-point flexural strength of the flat-printed coupon (`MPa`).
    pub yield_xy_mpa: f64,
    /// Exact 3-point flexural strength of the upright-printed coupon (`MPa`).
    pub yield_z_mpa: f64,
    /// In-plane flexural modulus (`MPa`), measured from deflection or scaled from material baseline.
    pub e_xy_mpa: f64,
    /// Z-axis flexural modulus (`MPa`), measured from deflection or scaled from material baseline.
    pub e_z_mpa: f64,
    /// Interlayer adhesion ratio `yield_z_mpa / yield_xy_mpa`.
    pub anisotropy_ratio_z_over_xy: f64,
    /// Estimated 1-sigma measurement & spool variability uncertainty (`%`).
    pub confidence_sigma_pct: f64,
    pub evidence: EvidenceKind,
    /// Diagnostic warnings (e.g., low Z/XY interlayer bonding ratio `< 0.35`).
    #[serde(default)]
    pub warnings: Vec<String>,
}

impl SpoolStrengthCalibration {
    /// Returns `true` when `anisotropy_ratio_z_over_xy < MIN_HEALTHY_ANISOTROPY_RATIO` (`0.35`).
    pub fn has_low_anisotropy_warning(&self) -> bool {
        self.anisotropy_ratio_z_over_xy < MIN_HEALTHY_ANISOTROPY_RATIO
    }

    /// Serialize this spool strength calibration profile to clean human-readable TOML.
    pub fn to_toml(&self) -> String {
        let mut out = String::new();
        out.push_str("# parts spool strength calibration profile\n");
        out.push_str(&format!(
            "coupon_id = \"{}\"\n",
            escape_toml_str(&self.coupon_id)
        ));
        out.push_str(&format!(
            "printer = \"{}\"\n",
            escape_toml_str(&self.printer)
        ));
        out.push_str(&format!(
            "material = \"{}\"\n",
            escape_toml_str(&self.material)
        ));
        out.push_str(&format!(
            "spool_id = \"{}\"\n",
            escape_toml_str(&self.spool_id)
        ));
        out.push_str(&format!("nozzle_mm = {:.3}\n", self.nozzle_mm));
        out.push_str(&format!("layer_mm = {:.3}\n", self.layer_mm));
        out.push_str(&format!("temp_c = {:.2}\n", self.temp_c));
        out.push_str(&format!(
            "measured_date = \"{}\"\n",
            escape_toml_str(&self.measured_date)
        ));
        out.push_str(&format!("span_mm = {:.4}\n", self.coupon.span_mm));
        out.push_str(&format!("width_mm = {:.4}\n", self.coupon.width_mm));
        out.push_str(&format!("thickness_mm = {:.4}\n", self.coupon.thickness_mm));
        out.push_str(&format!(
            "total_length_mm = {:.4}\n",
            self.coupon.total_length_mm
        ));
        out.push_str(&format!("xy_break_n = {:.6}\n", self.xy_break_n));
        out.push_str(&format!("z_break_n = {:.6}\n", self.z_break_n));
        if let Some(d) = self.xy_deflection_mm {
            out.push_str(&format!("xy_deflection_mm = {:.6}\n", d));
        }
        if let Some(d) = self.z_deflection_mm {
            out.push_str(&format!("z_deflection_mm = {:.6}\n", d));
        }
        out.push_str(&format!("yield_xy_mpa = {:.6}\n", self.yield_xy_mpa));
        out.push_str(&format!("yield_z_mpa = {:.6}\n", self.yield_z_mpa));
        out.push_str(&format!("e_xy_mpa = {:.6}\n", self.e_xy_mpa));
        out.push_str(&format!("e_z_mpa = {:.6}\n", self.e_z_mpa));
        out.push_str(&format!(
            "anisotropy_ratio_z_over_xy = {:.6}\n",
            self.anisotropy_ratio_z_over_xy
        ));
        out.push_str(&format!(
            "confidence_sigma_pct = {:.3}\n",
            self.confidence_sigma_pct
        ));
        out.push_str(&format!("evidence = \"{}\"\n", self.evidence.as_str()));
        if !self.warnings.is_empty() {
            let joined = self
                .warnings
                .iter()
                .map(|w| format!("\"{}\"", escape_toml_str(w)))
                .collect::<Vec<_>>()
                .join(", ");
            out.push_str(&format!("warnings = [{joined}]\n"));
        }
        out
    }

    /// Parse a [`SpoolStrengthCalibration`] from TOML without external dependencies.
    pub fn from_toml(src: &str) -> Result<Self, String> {
        let mut kv: HashMap<String, String> = HashMap::new();
        for (idx, raw_line) in src.lines().enumerate() {
            let line = strip_toml_comment(raw_line).trim();
            if line.is_empty() || line.starts_with('[') {
                continue;
            }
            let Some((k, v)) = line.split_once('=') else {
                return Err(format!(
                    "line {}: expected `key = value` in strength calibration TOML",
                    idx + 1
                ));
            };
            let key = k.trim().to_ascii_lowercase();
            let val = v.trim().to_string();
            if key.is_empty() || val.is_empty() {
                return Err(format!(
                    "line {}: empty key or value in strength calibration TOML",
                    idx + 1
                ));
            }
            kv.insert(key, val);
        }

        let get_str = |k: &str| -> Option<String> { kv.get(k).map(|v| unquote_toml_str(v)) };
        let req_f64 = |k: &str| -> Result<f64, String> {
            let raw = kv.get(k).ok_or_else(|| {
                format!("missing required key `{k}` in strength calibration TOML")
            })?;
            let val = raw
                .trim()
                .trim_matches('"')
                .parse::<f64>()
                .map_err(|_| format!("invalid float `{raw}` for `{k}`"))?;
            if !val.is_finite() {
                return Err(format!("non-finite float `{raw}` for `{k}`"));
            }
            Ok(val)
        };
        let opt_f64 = |k: &str| -> Result<Option<f64>, String> {
            let Some(raw) = kv.get(k) else {
                return Ok(None);
            };
            let val = raw
                .trim()
                .trim_matches('"')
                .parse::<f64>()
                .map_err(|_| format!("invalid float `{raw}` for `{k}`"))?;
            if !val.is_finite() {
                return Err(format!("non-finite float `{raw}` for `{k}`"));
            }
            Ok(Some(val))
        };

        let def = StrengthCouponSpec::default();
        let coupon = StrengthCouponSpec {
            span_mm: opt_f64("span_mm")?.unwrap_or(def.span_mm),
            width_mm: opt_f64("width_mm")?.unwrap_or(def.width_mm),
            thickness_mm: opt_f64("thickness_mm")?.unwrap_or(def.thickness_mm),
            total_length_mm: opt_f64("total_length_mm")?.unwrap_or(def.total_length_mm),
        };
        coupon.validate()?;

        let evidence = match get_str("evidence")
            .unwrap_or_else(|| "measured".into())
            .to_ascii_lowercase()
            .as_str()
        {
            "exact" => EvidenceKind::Exact,
            "calculated" => EvidenceKind::Calculated,
            "estimated" => EvidenceKind::Estimated,
            _ => EvidenceKind::Measured,
        };

        let warnings = kv
            .get("warnings")
            .map(|raw| parse_toml_string_array(raw))
            .unwrap_or_default();

        let yield_xy_mpa = req_f64("yield_xy_mpa")?;
        let yield_z_mpa = req_f64("yield_z_mpa")?;
        let e_xy_mpa = req_f64("e_xy_mpa")?;
        let e_z_mpa = req_f64("e_z_mpa")?;
        let anisotropy_ratio_z_over_xy = opt_f64("anisotropy_ratio_z_over_xy")?
            .unwrap_or_else(|| yield_z_mpa / yield_xy_mpa.max(1e-9));

        Ok(Self {
            coupon_id: get_str("coupon_id").unwrap_or_default(),
            printer: get_str("printer").unwrap_or_default(),
            material: get_str("material").unwrap_or_default(),
            spool_id: get_str("spool_id").unwrap_or_default(),
            nozzle_mm: opt_f64("nozzle_mm")?.unwrap_or(0.4),
            layer_mm: opt_f64("layer_mm")?.unwrap_or(0.2),
            temp_c: opt_f64("temp_c")?.unwrap_or(240.0),
            measured_date: get_str("measured_date").unwrap_or_default(),
            coupon,
            xy_break_n: opt_f64("xy_break_n")?.unwrap_or(0.0),
            z_break_n: opt_f64("z_break_n")?.unwrap_or(0.0),
            xy_deflection_mm: opt_f64("xy_deflection_mm")?,
            z_deflection_mm: opt_f64("z_deflection_mm")?,
            yield_xy_mpa,
            yield_z_mpa,
            e_xy_mpa,
            e_z_mpa,
            anisotropy_ratio_z_over_xy,
            confidence_sigma_pct: opt_f64("confidence_sigma_pct")?.unwrap_or(8.0),
            evidence,
            warnings,
        })
    }
}

/// Build BOTH exact analytic watertight B-rep 3-point bend coupons (`xy_bar` flat + `z_bar` upright):
/// - `xy_bar`: flat-printed horizontal bar with V-notch alignment marks at `x = ±span/2` and
///   dual tactile orientation bosses on the overhang end outside the loaded span.
/// - `z_bar`: upright-printed vertical bar on a wide detachable brim foot with a breakaway
///   V-groove neck, V-notch alignment marks at the support span lines, and a top Z-orientation boss.
pub fn build_strength_coupon_brep(spec: &StrengthCouponSpec) -> Vec<BRepSolid> {
    let eff = if spec.validate().is_ok() {
        *spec
    } else {
        StrengthCouponSpec::default()
    };

    let l = eff.total_length_mm as f32;
    let half_l = l * 0.5;
    let span = eff.span_mm as f32;
    let half_s = span * 0.5;
    let b = eff.width_mm as f32;
    let half_b = b * 0.5;
    let h = eff.thickness_mm as f32;
    let half_h = h * 0.5;

    let overhang = (half_l - half_s).max(1.0);
    let notch_d_xy = (0.06 * b).clamp(0.30, 0.70).min(half_b * 0.25);
    let notch_hw = (0.14 * overhang).clamp(0.25, 0.60).min(overhang * 0.35);

    // ------------------------------------------------------------------------
    // 1. Flat-printed `xy_bar` (length along X, width along Y, thickness along Z in [0, h])
    //    V-notch alignment marks sit exactly at the support lines `x = ±span/2` where M = 0,
    //    preserving the full cross-section `b × h` at midspan `x = 0`.
    // ------------------------------------------------------------------------
    let xy_pts = vec![
        Vec2::new(-half_l, -half_b),
        // Bottom-left V-notch at x = -span/2
        Vec2::new(-half_s - notch_hw, -half_b),
        Vec2::new(-half_s, -half_b + notch_d_xy),
        Vec2::new(-half_s + notch_hw, -half_b),
        // Bottom-right V-notch at x = +span/2
        Vec2::new(half_s - notch_hw, -half_b),
        Vec2::new(half_s, -half_b + notch_d_xy),
        Vec2::new(half_s + notch_hw, -half_b),
        Vec2::new(half_l, -half_b),
        Vec2::new(half_l, half_b),
        // Top-right V-notch at x = +span/2
        Vec2::new(half_s + notch_hw, half_b),
        Vec2::new(half_s, half_b - notch_d_xy),
        Vec2::new(half_s - notch_hw, half_b),
        // Top-left V-notch at x = -span/2
        Vec2::new(-half_s + notch_hw, half_b),
        Vec2::new(-half_s, half_b - notch_d_xy),
        Vec2::new(-half_s - notch_hw, half_b),
        Vec2::new(-half_l, half_b),
    ];
    let xy_prof = Profile2D::polygon(&xy_pts);
    let mut xy_bar = ops::extrude(&xy_prof, h, "xy_bar")
        .expect("xy_bar exact extrusion")
        .with_meta(
            "XY In-Plane Bend Coupon",
            "PETG",
            PartKind::Printed,
            [0.86, 0.50, 0.24],
            Vec3::new(0.0, -1.0, 0.0),
            1.27,
        );

    // Tactile dual-dot "XY" orientation embossment on the unloaded -X overhang end
    let emb_space_x = (overhang - notch_hw).max(0.0);
    let boss_d_xy = (emb_space_x * 0.45).min(b * 0.22).min(2.0);
    if boss_d_xy >= 0.8 && emb_space_x >= boss_d_xy + 0.6 {
        let emb_x = -(half_s + notch_hw + emb_space_x * 0.5);
        let emb_y = (half_b * 0.44).min(half_b - boss_d_xy * 0.65);
        if emb_y > boss_d_xy * 0.65 {
            if let Ok(with_a) =
                ops::add_boss(&xy_bar, "orient_xy_a", [emb_x, -emb_y], boss_d_xy, 0.0, 0.6)
            {
                xy_bar = with_a;
            }
            if let Ok(with_b) =
                ops::add_boss(&xy_bar, "orient_xy_b", [emb_x, emb_y], boss_d_xy, 0.0, 0.6)
            {
                xy_bar = with_b;
            }
        } else if let Ok(with_c) =
            ops::add_boss(&xy_bar, "orient_xy", [emb_x, 0.0], boss_d_xy, 0.0, 0.6)
        {
            xy_bar = with_c;
        }
    }

    // ------------------------------------------------------------------------
    // 2. Upright-printed `z_bar` (length along +Z, thickness along X, width along Y)
    //    Includes a wide detachable brim foot (`z in [0, foot_h]`), a breakaway V-score neck
    //    at `z = foot_h`, support-span V-notches at `z = foot_h + L/2 ± span/2`, and a raised
    //    orientation embossment on the top face `z = foot_h + L`.
    // ------------------------------------------------------------------------
    let foot_h = 1.6_f32;
    let foot_ext = (h * 1.5).clamp(5.0, 8.0);
    let neck_h = 0.6_f32.min(overhang * 0.25);
    let neck_inset = (0.08 * h).clamp(0.20, 0.45).min(half_h * 0.22);
    let notch_d_z = (0.08 * h).clamp(0.20, 0.45).min(half_h * 0.22);

    let z_bar_bot = foot_h;
    let z_mid = z_bar_bot + half_l;
    let z_low_n = z_mid - half_s;
    let z_high_n = z_mid + half_s;
    let z_top = z_bar_bot + l;
    let z_neck_top = (z_bar_bot + neck_h).min(z_low_n - notch_hw - 0.4);

    // 2D XZ silhouette (u = X, v = Z), strictly CCW
    let mut z_pts = Vec::with_capacity(24);
    z_pts.push(Vec2::new(-(half_h + foot_ext), 0.0));
    z_pts.push(Vec2::new(half_h + foot_ext, 0.0));
    z_pts.push(Vec2::new(half_h + foot_ext, foot_h));
    // Right breakaway neck
    if z_neck_top > z_bar_bot + 0.15 {
        z_pts.push(Vec2::new(half_h - neck_inset, z_bar_bot));
        z_pts.push(Vec2::new(half_h, z_neck_top));
    } else {
        z_pts.push(Vec2::new(half_h, z_bar_bot));
    }
    // Right-side support-span V-notches
    z_pts.push(Vec2::new(half_h, z_low_n - notch_hw));
    z_pts.push(Vec2::new(half_h - notch_d_z, z_low_n));
    z_pts.push(Vec2::new(half_h, z_low_n + notch_hw));
    z_pts.push(Vec2::new(half_h, z_high_n - notch_hw));
    z_pts.push(Vec2::new(half_h - notch_d_z, z_high_n));
    z_pts.push(Vec2::new(half_h, z_high_n + notch_hw));
    z_pts.push(Vec2::new(half_h, z_top));
    // Top face
    z_pts.push(Vec2::new(-half_h, z_top));
    // Left-side support-span V-notches
    z_pts.push(Vec2::new(-half_h, z_high_n + notch_hw));
    z_pts.push(Vec2::new(-half_h + notch_d_z, z_high_n));
    z_pts.push(Vec2::new(-half_h, z_high_n - notch_hw));
    z_pts.push(Vec2::new(-half_h, z_low_n + notch_hw));
    z_pts.push(Vec2::new(-half_h + notch_d_z, z_low_n));
    z_pts.push(Vec2::new(-half_h, z_low_n - notch_hw));
    // Left breakaway neck
    if z_neck_top > z_bar_bot + 0.15 {
        z_pts.push(Vec2::new(-half_h, z_neck_top));
        z_pts.push(Vec2::new(-half_h + neck_inset, z_bar_bot));
    } else {
        z_pts.push(Vec2::new(-half_h, z_bar_bot));
    }
    z_pts.push(Vec2::new(-(half_h + foot_ext), foot_h));

    let z_prof = Profile2D::polygon(&z_pts);
    let z_extruded = ops::extrude(&z_prof, b, "z_bar").expect("z_bar exact extrusion");
    // Rotate +90° about X so polygon Y becomes world +Z and extrusion Z becomes world -Y.
    let z_rot = ops::rotate_xyz(&z_extruded, 90.0, 0.0, 0.0);
    let y_offset = b + 16.0;
    let mut z_bar = ops::translate(&z_rot, 0.0, y_offset + half_b, 0.0).with_meta(
        "Z-Interlayer Upright Bend Coupon",
        "PETG",
        PartKind::Printed,
        [0.28, 0.62, 0.84],
        Vec3::new(0.0, 1.0, 0.0),
        1.27,
    );

    // Tactile single-dot "Z" orientation embossment on the top face (`z = z_top`)
    let boss_d_z = (h.min(b) * 0.55).clamp(0.8, 2.2);
    if boss_d_z < h - 0.6
        && boss_d_z < b - 0.6
        && let Ok(with_z_boss) =
            ops::add_boss(&z_bar, "orient_z", [0.0, y_offset], boss_d_z, 0.0, 0.6)
    {
        z_bar = with_z_boss;
    }

    vec![xy_bar, z_bar]
}

/// Build the combined tessellated [`SceneMesh`] containing both `xy_bar` and `z_bar` coupons.
pub fn build_strength_coupon_scene(spec: &StrengthCouponSpec) -> SceneMesh {
    let solids = build_strength_coupon_brep(spec);
    let title = format!(
        "Strength Calibration Coupons (span {:.0} × {:.0} × {:.1} mm)",
        spec.span_mm, spec.width_mm, spec.thickness_mm
    );
    ops::combine_solids(&title, &solids, 0.05)
}

/// Baseline `(e_xy_mpa, e_z_mpa, yield_xy_mpa, yield_z_mpa)` matching `parts-sim` filament tables
/// when optional deflection measurements are omitted.
fn material_baseline(material: &str) -> (f64, f64, f64, f64) {
    let up = material.trim().to_ascii_uppercase();
    if up.contains("PA12") || up.contains("NYLON") || up.contains("CF") {
        (6200.0, 2800.0, 76.0, 32.0)
    } else if up.contains("PLA") {
        (3100.0, 2100.0, 58.0, 28.0)
    } else if up.contains("ASA") || up.contains("ABS") {
        (2000.0, 1350.0, 44.0, 22.0)
    } else if up.contains("TPU") {
        (120.0, 95.0, 26.0, 18.0)
    } else {
        // PETG default
        (2100.0, 1450.0, 48.0, 24.0)
    }
}

/// Fit orthotropic flexural strength and stiffness constants from physical 3-point bend break tests.
///
/// Exact Euler-Bernoulli 3-point bending formulas (ASTM D790 / ISO 178):
/// - `yield_mpa = (3 * F * L_span) / (2 * b * h^2)`
/// - `E_mpa = (F * L_span^3) / (4 * b * h^3 * delta)` (when midspan deflection `delta` is measured;
///   otherwise scaled smoothly from the filament's baseline stiffness by `sqrt(yield / yield_base)`).
pub fn fit_spool_strength(
    m: &SpoolStrengthMeasurement,
) -> Result<SpoolStrengthCalibration, String> {
    m.coupon.validate()?;

    if !m.xy_break_n.is_finite() || m.xy_break_n <= 0.0 {
        return Err(format!(
            "xy_break_n ({}) must be finite and positive",
            m.xy_break_n
        ));
    }
    if !m.z_break_n.is_finite() || m.z_break_n <= 0.0 {
        return Err(format!(
            "z_break_n ({}) must be finite and positive",
            m.z_break_n
        ));
    }
    if !m.nozzle_mm.is_finite() || m.nozzle_mm <= 0.0 {
        return Err(format!(
            "nozzle_mm ({}) must be finite and positive",
            m.nozzle_mm
        ));
    }
    if !m.layer_mm.is_finite() || m.layer_mm <= 0.0 {
        return Err(format!(
            "layer_mm ({}) must be finite and positive",
            m.layer_mm
        ));
    }
    if !m.temp_c.is_finite() || m.temp_c <= 0.0 {
        return Err(format!("temp_c ({}) must be finite and positive", m.temp_c));
    }
    if let Some(d) = m.xy_deflection_mm
        && (!d.is_finite() || d <= 0.0)
    {
        return Err(format!(
            "xy_deflection_mm ({d}) must be finite and positive when provided"
        ));
    }
    if let Some(d) = m.z_deflection_mm
        && (!d.is_finite() || d <= 0.0)
    {
        return Err(format!(
            "z_deflection_mm ({d}) must be finite and positive when provided"
        ));
    }

    let span = m.coupon.span_mm;
    let b = m.coupon.width_mm;
    let h = m.coupon.thickness_mm;

    let yield_xy_mpa = (3.0 * m.xy_break_n * span) / (2.0 * b * h.powi(2));
    let yield_z_mpa = (3.0 * m.z_break_n * span) / (2.0 * b * h.powi(2));

    let (base_e_xy, base_e_z, base_y_xy, base_y_z) = material_baseline(&m.material);

    let e_xy_mpa = match m.xy_deflection_mm {
        Some(delta) => (m.xy_break_n * span.powi(3)) / (4.0 * b * h.powi(3) * delta),
        None => {
            let scale = (yield_xy_mpa / base_y_xy).clamp(0.25, 3.24).sqrt();
            base_e_xy * scale
        }
    };
    let e_z_mpa = match m.z_deflection_mm {
        Some(delta) => (m.z_break_n * span.powi(3)) / (4.0 * b * h.powi(3) * delta),
        None => {
            let scale = (yield_z_mpa / base_y_z).clamp(0.25, 3.24).sqrt();
            base_e_z * scale
        }
    };

    let anisotropy_ratio_z_over_xy = yield_z_mpa / yield_xy_mpa;

    let mut warnings = Vec::new();
    if anisotropy_ratio_z_over_xy < MIN_HEALTHY_ANISOTROPY_RATIO {
        warnings.push(format!(
            "Low Z/XY interlayer strength ratio ({anisotropy_ratio_z_over_xy:.3} < {MIN_HEALTHY_ANISOTROPY_RATIO:.2}): likely under-extrusion, moisture-contaminated filament, or too-low nozzle temperature ({:.0}°C).",
            m.temp_c
        ));
    }

    let both_deflections = m.xy_deflection_mm.is_some() && m.z_deflection_mm.is_some();
    let one_deflection = m.xy_deflection_mm.is_some() || m.z_deflection_mm.is_some();
    let mut confidence_sigma_pct = if both_deflections {
        6.0
    } else if one_deflection {
        8.0
    } else {
        10.0
    };
    if anisotropy_ratio_z_over_xy < MIN_HEALTHY_ANISOTROPY_RATIO {
        confidence_sigma_pct += 4.0;
    }

    let coupon_id = build_coupon_id(&m.printer, &m.material, &m.spool_id, &m.measured_date);

    Ok(SpoolStrengthCalibration {
        coupon_id,
        printer: m.printer.clone(),
        material: m.material.clone(),
        spool_id: m.spool_id.clone(),
        nozzle_mm: m.nozzle_mm,
        layer_mm: m.layer_mm,
        temp_c: m.temp_c,
        measured_date: m.measured_date.clone(),
        coupon: m.coupon,
        xy_break_n: m.xy_break_n,
        z_break_n: m.z_break_n,
        xy_deflection_mm: m.xy_deflection_mm,
        z_deflection_mm: m.z_deflection_mm,
        yield_xy_mpa,
        yield_z_mpa,
        e_xy_mpa,
        e_z_mpa,
        anisotropy_ratio_z_over_xy,
        confidence_sigma_pct,
        evidence: EvidenceKind::Measured,
        warnings,
    })
}

/// Convert a [`SpoolStrengthCalibration`] into a proof [`CheckItem`] (`DiagnosticCode::Cal`).
pub fn strength_calibration_to_check_item(cal: &SpoolStrengthCalibration) -> CheckItem {
    let low_aniso = cal.has_low_anisotropy_warning();
    let severity = if low_aniso {
        Severity::Warn
    } else {
        Severity::Pass
    };
    let detail = if low_aniso {
        cal.warnings.first().cloned().unwrap_or_else(|| {
            format!(
                "Spool `{}` Z/XY anisotropy ratio {:.3} is below {MIN_HEALTHY_ANISOTROPY_RATIO:.2} (check nozzle temp & extrusion).",
                cal.spool_id, cal.anisotropy_ratio_z_over_xy
            )
        })
    } else {
        format!(
            "Spool `{}` ({}, {:.0}°C) calibrated via 3-point bend coupons: XY {:.1} MPa / Z {:.1} MPa (Z/XY = {:.2}, E_xy = {:.0} MPa, E_z = {:.0} MPa).",
            cal.spool_id,
            cal.material,
            cal.temp_c,
            cal.yield_xy_mpa,
            cal.yield_z_mpa,
            cal.anisotropy_ratio_z_over_xy,
            cal.e_xy_mpa,
            cal.e_z_mpa,
        )
    };

    CheckItem {
        code: DiagnosticCode::Cal,
        severity,
        title: format!("Spool strength calibration ({})", cal.spool_id),
        face: None,
        detail,
        measured: format!(
            "XY {:.1} / Z {:.1} MPa (ratio {:.2})",
            cal.yield_xy_mpa, cal.yield_z_mpa, cal.anisotropy_ratio_z_over_xy
        ),
        limit: format!("Z/XY ≥ {MIN_HEALTHY_ANISOTROPY_RATIO:.2}"),
        evidence: cal.evidence,
        calibration: format!(
            "{} · {} · {} ({})",
            cal.printer, cal.material, cal.spool_id, cal.measured_date
        ),
    }
}

/// Save a [`SpoolStrengthCalibration`] as TOML on disk (creating parent directories as needed).
pub fn save_strength_calibration(
    cal: &SpoolStrengthCalibration,
    path: &Path,
) -> Result<(), String> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create directory {}: {e}", parent.display()))?;
    }
    fs::write(path, cal.to_toml()).map_err(|e| {
        format!(
            "failed to write strength calibration {}: {e}",
            path.display()
        )
    })
}

/// Load a [`SpoolStrengthCalibration`] from a TOML file on disk.
pub fn load_strength_calibration(path: &Path) -> Result<SpoolStrengthCalibration, String> {
    let src = fs::read_to_string(path).map_err(|e| {
        format!(
            "failed to read strength calibration {}: {e}",
            path.display()
        )
    })?;
    SpoolStrengthCalibration::from_toml(&src).map_err(|e| format!("{}: {e}", path.display()))
}

fn build_coupon_id(printer: &str, material: &str, spool_id: &str, date: &str) -> String {
    let slug = |s: &str| -> String {
        let mut out = String::new();
        let mut prev_dash = false;
        for ch in s.trim().chars() {
            if ch.is_ascii_alphanumeric() {
                out.push(ch.to_ascii_lowercase());
                prev_dash = false;
            } else if !out.is_empty() && !prev_dash {
                out.push('-');
                prev_dash = true;
            }
        }
        out.trim_end_matches('-').to_string()
    };
    let parts: Vec<String> = [slug(printer), slug(material), slug(spool_id), slug(date)]
        .into_iter()
        .filter(|p| !p.is_empty())
        .collect();
    if parts.is_empty() {
        "spool-strength-coupon".into()
    } else {
        parts.join("-")
    }
}

fn escape_toml_str(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"")
}

fn unquote_toml_str(raw: &str) -> String {
    let t = raw.trim();
    if t.len() >= 2 && t.starts_with('"') && t.ends_with('"') {
        t[1..t.len() - 1]
            .replace("\\\"", "\"")
            .replace("\\\\", "\\")
    } else if t.len() >= 2 && t.starts_with('\'') && t.ends_with('\'') {
        t[1..t.len() - 1].to_string()
    } else {
        t.to_string()
    }
}

fn strip_toml_comment(line: &str) -> &str {
    let mut in_double = false;
    let mut in_single = false;
    let mut escaped = false;
    for (idx, ch) in line.char_indices() {
        if escaped {
            escaped = false;
            continue;
        }
        match ch {
            '\\' if in_double => escaped = true,
            '"' if !in_single => in_double = !in_double,
            '\'' if !in_double => in_single = !in_single,
            '#' if !in_double && !in_single => return &line[..idx],
            _ => {}
        }
    }
    line
}

fn parse_toml_string_array(raw: &str) -> Vec<String> {
    let t = raw.trim();
    let inner = t
        .strip_prefix('[')
        .and_then(|s| s.strip_suffix(']'))
        .unwrap_or(t)
        .trim();
    if inner.is_empty() {
        return Vec::new();
    }
    let mut items = Vec::new();
    let mut cur = String::new();
    let mut in_double = false;
    let mut escaped = false;
    for ch in inner.chars() {
        if escaped {
            cur.push(ch);
            escaped = false;
            continue;
        }
        match ch {
            '\\' if in_double => {
                cur.push(ch);
                escaped = true;
            }
            '"' => {
                cur.push(ch);
                in_double = !in_double;
            }
            ',' if !in_double => {
                let s = unquote_toml_str(&cur);
                if !s.is_empty() {
                    items.push(s);
                }
                cur.clear();
            }
            _ => cur.push(ch),
        }
    }
    let last = unquote_toml_str(&cur);
    if !last.is_empty() {
        items.push(last);
    }
    items
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coupon_brep_and_scene_are_watertight() {
        let spec = StrengthCouponSpec::default();
        let solids = build_strength_coupon_brep(&spec);
        assert_eq!(solids.len(), 2);
        assert_eq!(solids[0].name, "xy_bar");
        assert_eq!(solids[1].name, "z_bar");

        for s in &solids {
            let topo = s.validate_topology();
            assert!(
                topo.valid
                    && topo.watertight
                    && topo.open_edges == 0
                    && topo.non_manifold_edges == 0,
                "coupon `{}` failed topology: {:?}",
                s.name,
                topo.errors
            );
            assert!(topo.volume_mm3 > 1500.0);
        }

        let scene = build_strength_coupon_scene(&spec);
        assert!(scene.watertight);
        assert_eq!(scene.parts.len(), 2);
    }

    #[test]
    fn exact_three_point_bend_mechanics_and_anisotropy_warning() {
        let spec = StrengthCouponSpec::default();
        let m = SpoolStrengthMeasurement {
            printer: "Bambu Lab P1S".into(),
            material: "PETG".into(),
            spool_id: "prusament-petg-01".into(),
            nozzle_mm: 0.4,
            layer_mm: 0.20,
            temp_c: 245.0,
            measured_date: "2026-12-28".into(),
            xy_break_n: 128.0,
            z_break_n: 64.0,
            xy_deflection_mm: Some(1.6),
            z_deflection_mm: Some(0.8),
            coupon: spec,
        };
        let cal = fit_spool_strength(&m).unwrap();
        assert!((cal.yield_xy_mpa - 48.0).abs() < 1e-9);
        assert!((cal.yield_z_mpa - 24.0).abs() < 1e-9);
        assert!((cal.e_xy_mpa - 2000.0).abs() < 1e-9);
        assert!((cal.e_z_mpa - 2000.0).abs() < 1e-9);
        assert!((cal.anisotropy_ratio_z_over_xy - 0.5).abs() < 1e-9);
        assert!(!cal.has_low_anisotropy_warning());
        assert!(cal.warnings.is_empty());
        assert_eq!(cal.evidence, EvidenceKind::Measured);
    }
}
