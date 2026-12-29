#![forbid(unsafe_code)]

use crate::{CalibrationProfile, Severity};
use parts_geom::{BRepSolid, PartKind, Profile2D, SceneMesh, SurfaceKind, Vec2, Vec3, ops};
use parts_lang::PartDoc;
use parts_lang::hardware::lookup_sku;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::Path;

/// Orientation of a printed cylindrical bore relative to the build plate (`+Z`).
///
/// FDM bore shrinkage differs substantially between vertical (XY plane) and horizontal
/// (bridged/sagged Z crown) bores; calibration profiles NEVER cross-inherit across orientations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BoreOrientation {
    Vertical,
    Horizontal,
    Angled,
}

impl BoreOrientation {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Vertical => "vertical",
            Self::Horizontal => "horizontal",
            Self::Angled => "angled",
        }
    }
}

/// Classify a cylindrical bore axis relative to build-plate `+Z`:
/// - `|axis.z| >= 0.85` -> [`BoreOrientation::Vertical`]
/// - `|axis.z| <= 0.15` -> [`BoreOrientation::Horizontal`]
/// - otherwise -> [`BoreOrientation::Angled`]
pub fn classify_bore_orientation(axis: Vec3) -> BoreOrientation {
    let ax = if axis.len() > 1e-6 {
        axis.normalize()
    } else {
        Vec3::Z
    };
    let az = ax.z.abs();
    if az >= 0.85 {
        BoreOrientation::Vertical
    } else if az <= 0.15 {
        BoreOrientation::Horizontal
    } else {
        BoreOrientation::Angled
    }
}

/// Calibrated bore-shrinkage model for a single [`BoreOrientation`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BoreCalibration {
    /// Positive shrinkage magnitude in mm (`printed_nominal = drawn_d - undersize_mm`).
    pub undersize_mm: f32,
    /// Caliper-measured repeatability half-band ±mm (`printed in [nom - rep, nom + rep]`).
    pub repeatability_mm: f32,
}

impl BoreCalibration {
    pub const fn new(undersize_mm: f32, repeatability_mm: f32) -> Self {
        Self {
            undersize_mm,
            repeatability_mm,
        }
    }

    pub fn is_valid(&self) -> bool {
        self.undersize_mm.is_finite()
            && self.repeatability_mm.is_finite()
            && self.repeatability_mm >= 0.0
    }
}

/// Result of worst-case interval `#FIT!` arithmetic for a printed bore.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoreFitOutcome {
    pub orientation: BoreOrientation,
    pub drawn_d_mm: f32,
    pub printed_min_mm: f32,
    pub printed_max_mm: f32,
    pub gap_min_mm: f32,
    pub gap_max_mm: f32,
    pub target_min_mm: f32,
    pub target_max_mm: f32,
    pub suggested_drawn_d_mm: f32,
    pub severity: Severity,
    pub detail: String,
}

/// Worst-case interval arithmetic for clearance/press fit between a printed bore and
/// mating hardware with manufacturer OD tolerance `[od_min, od_max]`:
///
/// - `printed_min = drawn_d - undersize_mm - repeatability_mm`
/// - `printed_max = drawn_d - undersize_mm + repeatability_mm`
/// - `gap_min = printed_min - od_max` (worst-case tightest fit)
/// - `gap_max = printed_max - od_min` (worst-case loosest fit)
/// - `suggested_drawn_d = ((od_max + target_min + od_min + target_max) * 0.5) + undersize_mm`
pub fn evaluate_bore_fit(
    label: &str,
    orientation: BoreOrientation,
    drawn_d: f32,
    bore_cal: BoreCalibration,
    od_band: (f32, f32),
    target_gap: (f32, f32),
) -> BoreFitOutcome {
    let (od_min, od_max) = od_band;
    let (target_min, target_max) = target_gap;
    let printed_min = drawn_d - bore_cal.undersize_mm - bore_cal.repeatability_mm;
    let printed_max = drawn_d - bore_cal.undersize_mm + bore_cal.repeatability_mm;
    let gap_min = printed_min - od_max;
    let gap_max = printed_max - od_min;
    let suggested_drawn_d =
        ((od_max + target_min + od_min + target_max) * 0.5) + bore_cal.undersize_mm;

    let eps = 1e-4_f32;
    let (severity, detail) = if gap_min < target_min - eps {
        (
            Severity::Fail,
            format!(
                "{label} ({} bore): drawn Ø{drawn_d:.2} mm prints Ø[{printed_min:.2}, {printed_max:.2}] mm → worst-case gap [{gap_min:+.3}, {gap_max:+.3}] mm binds below {target_min:+.2} mm limit. Suggested drawn Ø: {suggested_drawn_d:.2} mm.",
                orientation.as_str()
            ),
        )
    } else if gap_max > target_max + eps {
        (
            Severity::Fail,
            format!(
                "{label} ({} bore): drawn Ø{drawn_d:.2} mm prints Ø[{printed_min:.2}, {printed_max:.2}] mm → worst-case gap [{gap_min:+.3}, {gap_max:+.3}] mm exceeds {target_max:+.2} mm loose limit. Suggested drawn Ø: {suggested_drawn_d:.2} mm.",
                orientation.as_str()
            ),
        )
    } else {
        (
            Severity::Pass,
            format!(
                "{label} ({} bore): drawn Ø{drawn_d:.2} mm prints Ø[{printed_min:.2}, {printed_max:.2}] mm → worst-case gap [{gap_min:+.3}, {gap_max:+.3}] mm within [{target_min:+.2}, {target_max:+.2}] mm.",
                orientation.as_str()
            ),
        )
    };

    BoreFitOutcome {
        orientation,
        drawn_d_mm: drawn_d,
        printed_min_mm: printed_min,
        printed_max_mm: printed_max,
        gap_min_mm: gap_min,
        gap_max_mm: gap_max,
        target_min_mm: target_min,
        target_max_mm: target_max,
        suggested_drawn_d_mm: suggested_drawn_d,
        severity,
        detail,
    }
}

/// Worst-case interval check for heat-set insert melt-in pilot bores where the specification
/// constrains the printed bore diameter directly to `[target_min, target_max]`.
pub fn evaluate_pilot_bore_fit(
    label: &str,
    orientation: BoreOrientation,
    drawn_d: f32,
    bore_cal: BoreCalibration,
    target_printed_d: (f32, f32),
) -> BoreFitOutcome {
    let (target_min, target_max) = target_printed_d;
    let printed_min = drawn_d - bore_cal.undersize_mm - bore_cal.repeatability_mm;
    let printed_max = drawn_d - bore_cal.undersize_mm + bore_cal.repeatability_mm;
    let suggested_drawn_d = ((target_min + target_max) * 0.5) + bore_cal.undersize_mm;
    let eps = 1e-4_f32;

    let (severity, detail) = if printed_min < target_min - eps {
        (
            Severity::Fail,
            format!(
                "{label} ({} pilot): drawn Ø{drawn_d:.2} mm prints Ø[{printed_min:.2}, {printed_max:.2}] mm — too tight below Ø{target_min:.2}..{target_max:.2} mm spec. Suggested drawn Ø: {suggested_drawn_d:.2} mm.",
                orientation.as_str()
            ),
        )
    } else if printed_max > target_max + eps {
        (
            Severity::Fail,
            format!(
                "{label} ({} pilot): drawn Ø{drawn_d:.2} mm prints Ø[{printed_min:.2}, {printed_max:.2}] mm — too loose above Ø{target_min:.2}..{target_max:.2} mm spec (insert pull-out risk). Suggested drawn Ø: {suggested_drawn_d:.2} mm.",
                orientation.as_str()
            ),
        )
    } else {
        (
            Severity::Pass,
            format!(
                "{label} ({} pilot): drawn Ø{drawn_d:.2} mm prints Ø[{printed_min:.2}, {printed_max:.2}] mm within Ø{target_min:.2}..{target_max:.2} mm melt-in spec.",
                orientation.as_str()
            ),
        )
    };

    BoreFitOutcome {
        orientation,
        drawn_d_mm: drawn_d,
        printed_min_mm: printed_min,
        printed_max_mm: printed_max,
        gap_min_mm: printed_min,
        gap_max_mm: printed_max,
        target_min_mm: target_min,
        target_max_mm: target_max,
        suggested_drawn_d_mm: suggested_drawn_d,
        severity,
        detail,
    }
}

impl CalibrationProfile {
    /// Strict orientation-specific bore calibration lookup.
    ///
    /// NEVER cross-inherits: requesting `Horizontal` when `horizontal_bore` is `None`
    /// returns `None` (never falls back to `vertical_bore` or `angled_bore`).
    pub fn bore_calibration_for(&self, orientation: BoreOrientation) -> Option<BoreCalibration> {
        let cal = match orientation {
            BoreOrientation::Vertical => self.vertical_bore,
            BoreOrientation::Horizontal => self.horizontal_bore,
            BoreOrientation::Angled => self.angled_bore,
        };
        cal.filter(BoreCalibration::is_valid)
    }

    /// Serialize this calibration profile to clean human-readable TOML.
    pub fn to_toml(&self) -> String {
        let mut out = String::new();
        out.push_str("# parts physical calibration coupon\n");
        if !self.coupon_id.trim().is_empty() {
            out.push_str(&format!(
                "coupon_id = \"{}\"\n",
                escape_toml_str(&self.coupon_id)
            ));
        }
        out.push_str(&format!("name = \"{}\"\n", escape_toml_str(&self.name)));
        out.push_str(&format!(
            "printer = \"{}\"\n",
            escape_toml_str(&self.printer)
        ));
        out.push_str(&format!(
            "material = \"{}\"\n",
            escape_toml_str(&self.material)
        ));
        out.push_str(&format!("nozzle_mm = {:.2}\n", self.nozzle_mm));
        out.push_str(&format!("layer_mm = {:.2}\n", self.layer_mm));
        if !self.calibrated_date.trim().is_empty() {
            out.push_str(&format!(
                "measured_date = {}\n",
                self.calibrated_date.trim()
            ));
        }
        out.push_str(&format!(
            "xy_outer_offset_mm = {:.3}\n",
            self.xy_outer_growth_mm
        ));
        out.push_str(&format!("min_wall_mm = {:.2}\n", self.min_wall_mm));
        out.push_str(&format!(
            "max_overhang_deg = {:.1}\n",
            self.max_overhang_deg
        ));

        if let Some(v) = self.vertical_bore {
            out.push_str(&format!(
                "vertical_bore_undersize_mm = {:.3}\n",
                v.undersize_mm
            ));
            out.push_str(&format!(
                "vertical_repeatability_mm = {:.3}\n",
                v.repeatability_mm
            ));
        }
        if let Some(h) = self.horizontal_bore {
            out.push_str(&format!(
                "horizontal_bore_undersize_mm = {:.3}\n",
                h.undersize_mm
            ));
            out.push_str(&format!(
                "horizontal_repeatability_mm = {:.3}\n",
                h.repeatability_mm
            ));
        }
        if let Some(a) = self.angled_bore {
            out.push_str(&format!(
                "angled_bore_undersize_mm = {:.3}\n",
                a.undersize_mm
            ));
            out.push_str(&format!(
                "angled_repeatability_mm = {:.3}\n",
                a.repeatability_mm
            ));
        }
        out
    }

    /// Parse a calibration profile from TOML without external dependencies.
    ///
    /// Preserves strict non-inheritance: any omitted bore orientation remains `None`.
    pub fn from_toml(src: &str) -> Result<Self, String> {
        let mut kv: HashMap<String, String> = HashMap::new();
        for (idx, raw_line) in src.lines().enumerate() {
            let line = strip_toml_comment(raw_line).trim();
            if line.is_empty() || line.starts_with('[') {
                continue;
            }
            let Some((k, v)) = line.split_once('=') else {
                return Err(format!(
                    "line {}: expected `key = value` in calibration TOML",
                    idx + 1
                ));
            };
            let key = k.trim().to_ascii_lowercase();
            let val = v.trim().to_string();
            if key.is_empty() || val.is_empty() {
                return Err(format!(
                    "line {}: empty key or value in calibration TOML",
                    idx + 1
                ));
            }
            kv.insert(key, val);
        }

        let get_str = |keys: &[&str]| -> Option<String> {
            for &k in keys {
                if let Some(raw) = kv.get(k) {
                    return Some(unquote_toml_str(raw));
                }
            }
            None
        };
        let get_f32 = |keys: &[&str]| -> Result<Option<f32>, String> {
            for &k in keys {
                if let Some(raw) = kv.get(k) {
                    let s = raw.trim().trim_matches('"');
                    let v = s
                        .parse::<f32>()
                        .map_err(|_| format!("invalid float `{raw}` for `{k}`"))?;
                    if !v.is_finite() {
                        return Err(format!("non-finite float `{raw}` for `{k}`"));
                    }
                    return Ok(Some(v));
                }
            }
            Ok(None)
        };

        let printer = get_str(&["printer"]).unwrap_or_default();
        let material = get_str(&["material"]).unwrap_or_default();
        let nozzle_mm = get_f32(&["nozzle_mm"])?.unwrap_or(0.4);
        let layer_mm = get_f32(&["layer_mm", "z_layer_step_mm"])?.unwrap_or(0.20);
        let z_layer_step_mm = get_f32(&["z_layer_step_mm"])?.unwrap_or(layer_mm);
        let calibrated_date = get_str(&["measured_date", "calibrated_date"]).unwrap_or_default();
        let xy_outer_growth_mm =
            get_f32(&["xy_outer_offset_mm", "xy_outer_growth_mm"])?.unwrap_or(0.0);
        let min_wall_mm = get_f32(&["min_wall_mm"])?.unwrap_or((nozzle_mm * 4.0).max(1.2));
        let max_overhang_deg = get_f32(&["max_overhang_deg"])?.unwrap_or(48.0);
        let coupon_id = get_str(&["coupon_id"]).unwrap_or_default();

        // Both signed `-0.14` (doc convention) and unsigned `0.14` represent 0.14 mm bore undersize.
        let vertical_bore = match get_f32(&["vertical_bore_undersize_mm"])? {
            Some(u) => Some(BoreCalibration {
                undersize_mm: u.abs(),
                repeatability_mm: get_f32(&["vertical_repeatability_mm"])?
                    .unwrap_or(0.04)
                    .abs(),
            }),
            None => None,
        };
        let horizontal_bore = match get_f32(&["horizontal_bore_undersize_mm"])? {
            Some(u) => Some(BoreCalibration {
                undersize_mm: u.abs(),
                repeatability_mm: get_f32(&["horizontal_repeatability_mm"])?
                    .unwrap_or(0.06)
                    .abs(),
            }),
            None => None,
        };
        let angled_bore = match get_f32(&["angled_bore_undersize_mm"])? {
            Some(u) => Some(BoreCalibration {
                undersize_mm: u.abs(),
                repeatability_mm: get_f32(&["angled_repeatability_mm"])?.unwrap_or(0.05).abs(),
            }),
            None => None,
        };

        let xy_hole_shrink_mm = get_f32(&["xy_hole_shrink_mm"])?
            .map(f32::abs)
            .or_else(|| vertical_bore.map(|b| b.undersize_mm))
            .or_else(|| horizontal_bore.map(|b| b.undersize_mm))
            .unwrap_or(0.0);

        let name = get_str(&["name"]).unwrap_or_else(|| {
            if !printer.is_empty() && !material.is_empty() {
                format!("{printer} · {material} · {nozzle_mm:.2} mm")
            } else {
                "Custom Calibration".into()
            }
        });

        Ok(CalibrationProfile {
            name,
            printer,
            material,
            nozzle_mm,
            layer_mm,
            xy_hole_shrink_mm,
            xy_outer_growth_mm,
            z_layer_step_mm,
            min_wall_mm,
            max_overhang_deg,
            calibrated_date,
            vertical_bore,
            horizontal_bore,
            angled_bore,
            coupon_id,
        })
    }
}

/// Load a [`CalibrationProfile`] from a TOML file on disk.
pub fn load_calibration(path: &Path) -> Result<CalibrationProfile, String> {
    let src = fs::read_to_string(path)
        .map_err(|e| format!("failed to read calibration file {}: {e}", path.display()))?;
    CalibrationProfile::from_toml(&src).map_err(|e| format!("{}: {e}", path.display()))
}

/// Save a [`CalibrationProfile`] to a TOML file on disk (creating parent directories as needed).
pub fn save_calibration(cal: &CalibrationProfile, path: &Path) -> Result<(), String> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create directory {}: {e}", parent.display()))?;
    }
    fs::write(path, cal.to_toml())
        .map_err(|e| format!("failed to write calibration file {}: {e}", path.display()))
}

// ============================================================================
// Parametric 5-Minute Calibration Coupon Generator
// ============================================================================

/// Build a compact (~56×28×12 mm) watertight exact B-rep calibration coupon containing:
/// - Vertical Z through-bores: `Ø3.2, 4.0, 5.0, 8.0 mm` (`coupon.v_bore_32`, `coupon.v_bore_40`,
///   `coupon.v_bore_50`, `coupon.v_bore_80`)
/// - Outer calibration boss: `Ø10.0 mm` (`coupon.outer_boss_10`)
/// - Horizontal Y through-bores on a raised rib: `Ø4.0, 8.0 mm` (`coupon.h_bore_40`, `coupon.h_bore_80`)
/// - 14.0 mm clear calibration bridge arch (`coupon.bridge_14`)
pub fn build_calibration_coupon(printer: &str, nozzle_mm: f32) -> SceneMesh {
    let solid = build_calibration_coupon_brep(printer, nozzle_mm);
    let scene_name = if printer.trim().is_empty() {
        format!("Calibration Coupon ({nozzle_mm:.2} mm nozzle)")
    } else {
        format!(
            "Calibration Coupon · {} ({nozzle_mm:.2} mm)",
            printer.trim()
        )
    };
    ops::combine_solids(&scene_name, &[solid], 0.05)
}

/// Build the underlying watertight [`BRepSolid`] for [`build_calibration_coupon`].
pub fn build_calibration_coupon_brep(printer: &str, nozzle_mm: f32) -> BRepSolid {
    let nozzle = if nozzle_mm.is_finite() && nozzle_mm > 0.1 {
        nozzle_mm.clamp(0.2, 1.0)
    } else {
        0.4
    };
    let deck_h = (nozzle * 7.5).clamp(2.8, 3.6);
    let roof_t = (nozzle * 6.0).clamp(2.4, 3.2);
    let total_h = 12.0_f32;
    let bridge_z = total_h - roof_t;
    let depth_y = 28.0_f32;

    // 2D XZ silhouette extruded along Y:
    // - Deck:          x in [-28.0, -6.0], z in [0, deck_h]   (22 mm wide)
    // - Raised rib:    x in [-6.0, +11.6], z in [0, 12.0]     (17.6 mm wide, holds horizontal bores)
    // - Bridge span:   x in [+11.6, +25.6], z in [bridge_z, 12.0] (14.0 mm exact clear bridge)
    // - Right pier:    x in [+25.6, +28.0], z in [0, 12.0]    (2.4 mm pier)
    let profile = Profile2D::polygon(&[
        Vec2::new(-28.0, 0.0),
        Vec2::new(11.6, 0.0),
        Vec2::new(11.6, bridge_z),
        Vec2::new(25.6, bridge_z),
        Vec2::new(25.6, 0.0),
        Vec2::new(28.0, 0.0),
        Vec2::new(28.0, total_h),
        Vec2::new(-6.0, total_h),
        Vec2::new(-6.0, deck_h),
        Vec2::new(-28.0, deck_h),
    ]);

    let extruded = ops::extrude(&profile, depth_y, "coupon").expect("coupon XZ extrusion");
    // Rotate +90° around X: (x, y, z) -> (x, -z, y), placing Z-up height in [0, 12] and Y in [-28, 0]
    let rotated = ops::rotate_xyz(&extruded, 90.0, 0.0, 0.0);
    let mut coupon = ops::translate(&rotated, 0.0, depth_y * 0.5, 0.0).with_meta(
        if printer.trim().is_empty() {
            "5-Minute Calibration Coupon".into()
        } else {
            format!("Calibration Coupon ({})", printer.trim())
        },
        "PETG",
        PartKind::Printed,
        [0.86, 0.50, 0.24],
        Vec3::ZERO,
        1.27,
    );

    // Name the 14 mm bridge underside face cleanly for downstream inspection
    for f in &mut coupon.faces {
        if let parts_geom::AnalyticSurface::Plane { origin, normal, .. } = f.surface
            && normal.normalize().z < -0.95
            && (origin.z - bridge_z).abs() < 0.15
        {
            f.path = "coupon.bridge_14".into();
        }
    }

    // 1. Vertical Z through-bores: Ø3.2, 4.0, 5.0, 8.0 mm on the deck (`x in [-28, -6]`)
    let vertical_bores = [
        ("v_bore_32", [-24.0_f32, -7.8_f32], 3.2_f32),
        ("v_bore_40", [-17.5, -8.5], 4.0),
        ("v_bore_50", [-10.4, -8.5], 5.0),
        ("v_bore_80", [-22.0, 7.6], 8.0),
    ];
    for (name, xy, dia) in vertical_bores {
        let spec = ops::BoreSpec::through(name, xy, dia);
        coupon = ops::add_bore(&coupon, spec)
            .unwrap_or_else(|e| panic!("coupon vertical bore `{name}` failed: {e}"));
    }

    // 2. Outer calibration boss: Ø10.0 mm on the deck top face (`coupon.outer_boss_10`)
    coupon = ops::add_boss(&coupon, "outer_boss_10", [-12.8, 2.0], 10.0, 0.0, 4.0)
        .expect("coupon outer_boss_10");
    for f in &mut coupon.faces {
        if f.path == "coupon.outer_boss_10_outer" {
            f.path = "coupon.outer_boss_10".into();
        }
    }

    // 3. Horizontal Y through-bores: Ø4.0, 8.0 mm on the raised rib (`x in [-6.0, +11.6]`)
    // For axis = Vec3::Y, `ops::add_bore` maps center_xy = [cx, -cz] -> world (cx, 0, cz).
    let horizontal_bores = [
        ("h_bore_40", [-2.2_f32, -6.2_f32], 4.0_f32),
        ("h_bore_80", [5.7, -6.0], 8.0),
    ];
    for (name, xz_mapped, dia) in horizontal_bores {
        let mut spec = ops::BoreSpec::through(name, xz_mapped, dia);
        spec.axis = Vec3::Y;
        coupon = ops::add_bore(&coupon, spec)
            .unwrap_or_else(|e| panic!("coupon horizontal bore `{name}` failed: {e}"));
    }

    coupon
}

// ============================================================================
// 1-to-1 Cylindrical Bore Metrology
// ============================================================================

/// An extracted inward cylindrical bore belonging to a printed solid.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CylindricalBore {
    pub face_id: u32,
    pub face_path: String,
    pub part_id: u32,
    pub drawn_d_mm: f32,
    pub axis: Vec3,
    pub orientation: BoreOrientation,
    pub centroid: Vec3,
}

/// A unique 1-to-1 match between one bought hardware instance and one printed cylindrical bore.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoreMatch {
    pub buy_name: String,
    pub sku: String,
    pub instance_index: usize,
    pub face_id: u32,
    pub face_path: String,
    pub drawn_d_mm: f32,
    pub orientation: BoreOrientation,
    pub centroid: Vec3,
}

/// Summary of 1-to-1 bore matching across all `buy` requirements in a [`PartDoc`].
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BoreMetrologyReport {
    pub bores: Vec<CylindricalBore>,
    pub matches: Vec<BoreMatch>,
    /// `(buy_name, sku, missing_count)` for any requirement with fewer unique bores than `qty`.
    pub unmatched_requirements: Vec<(String, String, usize)>,
}

/// Extract all inward-facing printed cylindrical bores from `mesh` (filtering out outward bosses,
/// shafts, and bought hardware faces using exact surface curvature sign).
pub fn extract_printed_bores(mesh: &SceneMesh) -> Vec<CylindricalBore> {
    let mut verts_by_face: HashMap<u32, Vec<(Vec3, Vec3)>> = HashMap::new();
    for v in &mesh.vertices {
        verts_by_face
            .entry(v.face_id)
            .or_default()
            .push((Vec3::from_array(v.pos), Vec3::from_array(v.normal)));
    }

    let mut bores = Vec::new();
    for face in &mesh.faces {
        if face.is_bought {
            continue;
        }
        let SurfaceKind::Cylinder { radius, axis } = face.kind else {
            continue;
        };
        if !radius.is_finite() || radius <= 0.1 {
            continue;
        }
        if !is_inward_cylinder(verts_by_face.get(&face.face_id), axis) {
            continue;
        }
        let norm_axis = if axis.len() > 1e-6 {
            axis.normalize()
        } else {
            Vec3::Z
        };
        bores.push(CylindricalBore {
            face_id: face.face_id,
            face_path: face.path.clone(),
            part_id: face.part_id,
            drawn_d_mm: 2.0 * radius,
            axis: norm_axis,
            orientation: classify_bore_orientation(norm_axis),
            centroid: face.centroid,
        });
    }
    bores
}

/// Mean-curvature sign test for cylindrical faces:
/// On an inward bore, vertex normals point toward the axis so `(p_j - p_i)·(n_j - n_i) < 0`.
/// On an outward boss/shaft, `(p_j - p_i)·(n_j - n_i) > 0`.
fn is_inward_cylinder(verts: Option<&Vec<(Vec3, Vec3)>>, axis: Vec3) -> bool {
    let Some(verts) = verts else {
        return true;
    };
    if verts.len() < 3 {
        return true;
    }
    let ax = if axis.len() > 1e-6 {
        axis.normalize()
    } else {
        Vec3::Z
    };
    let step = (verts.len() / 24).max(1);
    let sampled: Vec<(Vec3, Vec3)> = verts.iter().step_by(step).copied().collect();
    let mut score = 0.0_f32;
    for i in 0..sampled.len() {
        let (pi, ni) = sampled[i];
        let ni_perp = ni.sub(ax.scale(ni.dot(ax)));
        for &(pj, nj) in sampled.iter().skip(i + 1) {
            let dp = pj.sub(pi);
            let dp_perp = dp.sub(ax.scale(dp.dot(ax)));
            if dp_perp.len_sq() < 1e-6 {
                continue;
            }
            let nj_perp = nj.sub(ax.scale(nj.dot(ax)));
            score += dp_perp.dot(nj_perp.sub(ni_perp));
        }
    }
    score < 0.0
}

/// Match every `buy` hardware SKU requirement (`qty` instances) to a UNIQUE printed cylindrical bore
/// in `mesh.faces` (strictly 1-to-1: no single bore can satisfy two bought components).
pub fn match_hardware_bores_1to1(doc: &PartDoc, mesh: &SceneMesh) -> BoreMetrologyReport {
    let bores = extract_printed_bores(mesh);
    if doc.bought.is_empty() {
        return BoreMetrologyReport {
            bores,
            matches: Vec::new(),
            unmatched_requirements: Vec::new(),
        };
    }

    // Collect placed bought-part centroids grouped by normalized SKU so spatial proximity wins
    // when multiple identical SKUs exist.
    let mut placed_by_sku: HashMap<String, Vec<Vec3>> = HashMap::new();
    for part in &mesh.parts {
        if let PartKind::Bought { sku } = &part.kind {
            placed_by_sku
                .entry(sku.trim().to_ascii_lowercase())
                .or_default()
                .push(part.bounds.center());
        }
    }

    struct ReqInstance {
        buy_name: String,
        sku: String,
        instance_index: usize,
        ideal_d: f32,
        min_d: f32,
        max_d: f32,
        hint_pos: Option<Vec3>,
    }

    let mut reqs: Vec<ReqInstance> = Vec::new();
    let mut sku_cursor: HashMap<String, usize> = HashMap::new();

    for buy in &doc.bought {
        let sku_norm = buy.sku.trim().to_ascii_lowercase();
        let Some(spec) = lookup_sku(&sku_norm) else {
            continue;
        };
        let (ideal_d, min_d, max_d) = sku_bore_match_window(spec);
        let placed = placed_by_sku.get(&sku_norm);
        for inst in 0..(buy.qty as usize) {
            let cur = sku_cursor.entry(sku_norm.clone()).or_insert(0);
            let hint_pos = placed.and_then(|v| v.get(*cur).copied());
            *cur += 1;
            reqs.push(ReqInstance {
                buy_name: buy.name.clone(),
                sku: sku_norm.clone(),
                instance_index: inst,
                ideal_d,
                min_d,
                max_d,
                hint_pos,
            });
        }
    }

    // Build all admissible `(req_idx, bore_idx, cost)` edges and assign greedily by global lowest cost
    // so tighter/closer bore-SKU pairs always claim their exact mating bore first.
    let mut edges: Vec<(f32, usize, usize)> = Vec::new();
    for (ri, req) in reqs.iter().enumerate() {
        for (bi, bore) in bores.iter().enumerate() {
            if bore.drawn_d_mm < req.min_d || bore.drawn_d_mm > req.max_d {
                continue;
            }
            let d_err = (bore.drawn_d_mm - req.ideal_d).abs();
            let pos_cost = req
                .hint_pos
                .map(|hp| {
                    // Radial distance perpendicular to bore axis + mild axial offset
                    let delta = hp.sub(bore.centroid);
                    let axial = delta.dot(bore.axis).abs();
                    let radial = delta.sub(bore.axis.scale(delta.dot(bore.axis))).len();
                    radial * 2.0 + axial * 0.15
                })
                .unwrap_or(0.0);
            let cost = d_err * 4.0 + pos_cost;
            edges.push((cost, ri, bi));
        }
    }
    edges.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| a.1.cmp(&b.1))
            .then_with(|| a.2.cmp(&b.2))
    });

    let mut matched_req: Vec<Option<usize>> = vec![None; reqs.len()];
    let mut used_bores: HashSet<usize> = HashSet::new();
    for (_cost, ri, bi) in edges {
        if matched_req[ri].is_none() && !used_bores.contains(&bi) {
            matched_req[ri] = Some(bi);
            used_bores.insert(bi);
        }
    }

    let mut matches = Vec::new();
    let mut unmatched_counts: HashMap<(String, String), usize> = HashMap::new();

    for (ri, req) in reqs.iter().enumerate() {
        if let Some(bi) = matched_req[ri] {
            let bore = &bores[bi];
            matches.push(BoreMatch {
                buy_name: req.buy_name.clone(),
                sku: req.sku.clone(),
                instance_index: req.instance_index,
                face_id: bore.face_id,
                face_path: bore.face_path.clone(),
                drawn_d_mm: bore.drawn_d_mm,
                orientation: bore.orientation,
                centroid: bore.centroid,
            });
        } else {
            *unmatched_counts
                .entry((req.buy_name.clone(), req.sku.clone()))
                .or_insert(0) += 1;
        }
    }

    let mut unmatched_requirements: Vec<(String, String, usize)> = unmatched_counts
        .into_iter()
        .map(|((name, sku), cnt)| (name, sku, cnt))
        .collect();
    unmatched_requirements.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

    BoreMetrologyReport {
        bores,
        matches,
        unmatched_requirements,
    }
}

/// Plausible drawn-diameter search window `(ideal_d, min_d, max_d)` for a hardware SKU.
/// Intentionally wider than the pass band so tight or loose bores still match and are caught
/// by `#FIT!` rather than silently ignored, while excluding counterbore head bores or unrelated holes.
fn sku_bore_match_window(spec: &parts_lang::HardwareSpec) -> (f32, f32, f32) {
    if spec.is_insert() {
        (
            spec.pilot_d_mm,
            (spec.pilot_d_mm - 1.2).max(1.0),
            spec.od_mm + 1.5,
        )
    } else if spec.is_screw() {
        // Keep max_d below counterbore head diameter so shank bores beat counterbore walls.
        let max_d = (spec.head_d_mm - 0.35).max(spec.clearance_d_mm + 1.2);
        (spec.clearance_d_mm, (spec.od_mm - 0.8).max(1.0), max_d)
    } else if spec.is_bearing() {
        (
            spec.pilot_d_mm,
            (spec.od_mm - 2.0).max(2.0),
            spec.od_mm + 3.0,
        )
    } else if spec.is_magnet() {
        (
            spec.pilot_d_mm,
            (spec.od_mm - 1.5).max(2.0),
            spec.od_mm + 2.0,
        )
    } else {
        (
            spec.pilot_d_mm,
            (spec.od_mm - 1.0).max(1.0),
            spec.od_mm + 1.8,
        )
    }
}

/// Default target gap `(min_gap, max_gap)` for non-insert SKUs when no explicit `gap:` range is given.
pub fn default_sku_gap_range(spec: &parts_lang::HardwareSpec) -> (f32, f32) {
    if spec.is_screw() {
        (0.10, 0.75)
    } else if spec.is_bearing() {
        (0.04, 0.24)
    } else if spec.is_magnet() {
        (0.02, 0.28)
    } else if spec.is_pin() {
        (-0.04, 0.18)
    } else {
        (0.04, 0.30)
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
