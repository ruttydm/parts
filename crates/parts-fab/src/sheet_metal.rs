use parts_geom::SceneMesh;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::PI;

/// Industrial sheet-metal stock materials with SendCutSend / Protolabs shop specifications.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SheetMaterial {
    /// 5052-H32 Aluminum: excellent formability, standard shop K = 0.40, Rmin = 1.0T.
    Al5052H32,
    /// 6061-T6 Aluminum: high strength but prone to outer-fiber bend cracking, Rmin = 2.0T.
    Al6061T6,
    /// 1008/1018 Cold-Rolled Mild Steel: K = 0.44, Rmin = 1.0T.
    MildSteel1008,
    /// 304 Austenitic Stainless Steel: work-hardening, K = 0.45, Rmin = 1.2T, Dmin = 1.2T.
    Stainless304,
    /// 260 Cartridge Brass: ductile forming, K = 0.38, Rmin = 1.0T.
    Brass260,
    /// 110 Electrolytic Tough-Pitch Copper: very ductile, K = 0.36, Rmin = 0.8T.
    Copper110,
}

impl SheetMaterial {
    /// All supported sheet-metal stock alloys.
    pub const fn all() -> &'static [Self] {
        &[
            Self::Al5052H32,
            Self::Al6061T6,
            Self::MildSteel1008,
            Self::Stainless304,
            Self::Brass260,
            Self::Copper110,
        ]
    }

    /// Human-readable industrial material name.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Al5052H32 => "5052-H32 Aluminum",
            Self::Al6061T6 => "6061-T6 Aluminum",
            Self::MildSteel1008 => "1008 Mild Steel",
            Self::Stainless304 => "304 Stainless Steel",
            Self::Brass260 => "260 Cartridge Brass",
            Self::Copper110 => "110 Copper",
        }
    }

    /// Compact DXF/title-block shop alloy code.
    pub const fn short_code(self) -> &'static str {
        match self {
            Self::Al5052H32 => "AL5052-H32",
            Self::Al6061T6 => "AL6061-T6",
            Self::MildSteel1008 => "STEEL-1008",
            Self::Stainless304 => "SS304",
            Self::Brass260 => "BRASS-260",
            Self::Copper110 => "CU-110",
        }
    }

    /// Default air-bending neutral-axis K-factor.
    pub const fn default_k_factor(self) -> f64 {
        match self {
            Self::Al5052H32 => 0.40,
            Self::Al6061T6 => 0.42,
            Self::MildSteel1008 => 0.44,
            Self::Stainless304 => 0.45,
            Self::Brass260 => 0.38,
            Self::Copper110 => 0.36,
        }
    }

    /// Minimum inside bend radius as a multiple of sheet thickness `T`.
    pub const fn min_bend_radius_factor(self) -> f64 {
        match self {
            Self::Al5052H32 => 1.0,
            Self::Al6061T6 => 2.0,
            Self::MildSteel1008 => 1.0,
            Self::Stainless304 => 1.2,
            Self::Brass260 => 1.0,
            Self::Copper110 => 0.8,
        }
    }

    /// Minimum safe inside bend radius in millimeters for thickness `T`.
    pub fn min_bend_radius_mm(self, thickness_mm: f64) -> f64 {
        self.min_bend_radius_factor() * thickness_mm
    }

    /// Minimum laser-pierceable circular hole diameter as a multiple of sheet thickness `T`.
    pub const fn min_hole_diam_factor(self) -> f64 {
        match self {
            Self::Al5052H32 => 1.0,
            Self::Al6061T6 => 1.0,
            Self::MildSteel1008 => 1.0,
            Self::Stainless304 => 1.2,
            Self::Brass260 => 1.0,
            Self::Copper110 => 1.0,
        }
    }

    /// Minimum laser-cut circular hole diameter in millimeters for thickness `T`.
    pub fn min_hole_diam_mm(self, thickness_mm: f64) -> f64 {
        self.min_hole_diam_factor() * thickness_mm
    }

    /// Typical tensile yield strength (MPa).
    pub const fn yield_mpa(self) -> f64 {
        match self {
            Self::Al5052H32 => 193.0,
            Self::Al6061T6 => 276.0,
            Self::MildSteel1008 => 285.0,
            Self::Stainless304 => 215.0,
            Self::Brass260 => 200.0,
            Self::Copper110 => 220.0,
        }
    }

    /// Material mass density in g/cm³.
    pub const fn density_g_cm3(self) -> f64 {
        match self {
            Self::Al5052H32 => 2.68,
            Self::Al6061T6 => 2.70,
            Self::MildSteel1008 => 7.87,
            Self::Stainless304 => 8.00,
            Self::Brass260 => 8.53,
            Self::Copper110 => 8.94,
        }
    }

    /// Material mass density in kg/m³.
    pub fn density_kg_m3(self) -> f64 {
        self.density_g_cm3() * 1000.0
    }

    /// Parse a user-supplied material name or alloy code (case-insensitive).
    pub fn from_name(raw: &str) -> Option<Self> {
        let s = raw.trim().to_ascii_lowercase();
        if s.contains("5052") || s == "al" || s == "aluminum" || s == "aluminium" {
            Some(Self::Al5052H32)
        } else if s.contains("6061") {
            Some(Self::Al6061T6)
        } else if s.contains("304") || s.contains("stainless") || s == "ss" {
            Some(Self::Stainless304)
        } else if s.contains("1008") || s.contains("1018") || s.contains("steel") {
            Some(Self::MildSteel1008)
        } else if s.contains("260") || s.contains("brass") {
            Some(Self::Brass260)
        } else if s.contains("110") || s.contains("copper") || s == "cu" {
            Some(Self::Copper110)
        } else {
            None
        }
    }
}

// ============================================================================
// Exact Analytical K-Factor Bend Math (f64)
// ============================================================================

/// Neutral axis bend radius: `R_n = R_in + K * T`.
#[inline]
pub fn neutral_axis_radius_mm(inner_radius_mm: f64, thickness_mm: f64, k_factor: f64) -> f64 {
    inner_radius_mm + k_factor * thickness_mm
}

/// Exact arc length of the neutral axis through the bend zone:
/// `BA = theta_rad * (R_in + K * T)`.
#[inline]
pub fn bend_allowance_mm(
    angle_deg: f64,
    inner_radius_mm: f64,
    thickness_mm: f64,
    k_factor: f64,
) -> f64 {
    angle_deg.to_radians() * neutral_axis_radius_mm(inner_radius_mm, thickness_mm, k_factor)
}

/// Outside setback from the virtual sharp apex (outside mold line) to the bend tangent line:
/// `OSSB = tan(theta / 2) * (R_in + T)`.
#[inline]
pub fn outside_setback_mm(angle_deg: f64, inner_radius_mm: f64, thickness_mm: f64) -> f64 {
    (angle_deg.to_radians() * 0.5).tan() * (inner_radius_mm + thickness_mm)
}

/// Bend deduction subtracted from the sum of outside flange lengths to obtain developed flat length:
/// `BD = 2 * OSSB - BA`.
#[inline]
pub fn bend_deduction_mm(
    angle_deg: f64,
    inner_radius_mm: f64,
    thickness_mm: f64,
    k_factor: f64,
) -> f64 {
    let ossb = outside_setback_mm(angle_deg, inner_radius_mm, thickness_mm);
    let ba = bend_allowance_mm(angle_deg, inner_radius_mm, thickness_mm, k_factor);
    2.0 * ossb - ba
}

// ============================================================================
// Parametric Sheet-Metal Part Specification
// ============================================================================

/// Press-brake bend folding direction relative to the flat pattern face (+Z).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BendDirection {
    /// Flange bends upward (+Z, toward viewer).
    Up,
    /// Flange bends downward (-Z, away from viewer).
    Down,
}

impl BendDirection {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Up => "UP",
            Self::Down => "DOWN",
        }
    }
}

/// Edge of the rectangular base plate to which a flange is attached.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FlangeEdge {
    /// `-Y` edge of base plate (`y = 0`).
    Bottom,
    /// `+X` edge of base plate (`x = base_width_mm`).
    Right,
    /// `+Y` edge of base plate (`y = base_length_mm`).
    Top,
    /// `-X` edge of base plate (`x = 0`).
    Left,
}

impl FlangeEdge {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Bottom => "bottom",
            Self::Right => "right",
            Self::Top => "top",
            Self::Left => "left",
        }
    }
}

/// Circular laser-cut hole in the base plate or on a bent flange.
///
/// - On the **base plate**, `center_xy = [x, y]` is measured from the base bottom-left corner `(0, 0)`.
/// - On a **flange**, `center_xy = [u, v]` where `u` is along the flange width (`0..width_mm`) and
///   `v` is outward from the outside mold line (`0..length_mm`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SheetHole {
    pub name: String,
    pub center_xy: [f64; 2],
    pub diameter_mm: f64,
}

/// One bent flange attached to an edge of the sheet-metal base plate.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SheetFlange {
    pub name: String,
    /// Outside flange length from the outside mold line to the flange tip (mm).
    pub length_mm: f64,
    /// Flange width along the attached base edge (mm), centered on the edge.
    pub width_mm: f64,
    /// Bend angle in degrees (typically `90.0`; valid `(0, 175)`).
    pub bend_angle_deg: f64,
    /// Inside bend radius (mm).
    pub inner_radius_mm: f64,
    pub direction: BendDirection,
    pub attached_edge: FlangeEdge,
    /// Corner bend-relief notch width (mm) on each side of a partial-width flange.
    pub relief_width_mm: f64,
    /// Corner bend-relief notch depth (mm) cut inward from the base edge.
    pub relief_depth_mm: f64,
    pub holes: Vec<SheetHole>,
}

/// Complete parametric specification for a bent sheet-metal part.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SheetPartSpec {
    pub name: String,
    pub material: SheetMaterial,
    pub thickness_mm: f64,
    pub k_factor_override: Option<f64>,
    /// Outside base plate dimension along X (mm).
    pub base_width_mm: f64,
    /// Outside base plate dimension along Y (mm).
    pub base_length_mm: f64,
    pub base_holes: Vec<SheetHole>,
    pub flanges: Vec<SheetFlange>,
}

impl SheetPartSpec {
    /// Active K-factor (override if supplied, otherwise material default).
    pub fn effective_k_factor(&self) -> f64 {
        self.k_factor_override
            .unwrap_or_else(|| self.material.default_k_factor())
    }
}

// ============================================================================
// Flat-Pattern Unfold Report & SendCutSend-Grade DFM
// ============================================================================

/// Circular hole positioned in normalized flat-pattern coordinates (`min = [0, 0]`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FlatHole {
    pub name: String,
    pub source_region: String,
    pub center_xy: [f64; 2],
    pub diameter_mm: f64,
}

/// Bend centerline positioned in normalized flat-pattern coordinates (`min = [0, 0]`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FlatBendLine {
    pub flange_name: String,
    pub edge: FlangeEdge,
    pub start_xy: [f64; 2],
    pub end_xy: [f64; 2],
    pub direction: BendDirection,
    pub angle_deg: f64,
    pub inner_radius_mm: f64,
    pub bend_allowance_mm: f64,
    pub outside_setback_mm: f64,
    pub bend_deduction_mm: f64,
    pub neutral_axis_radius_mm: f64,
    pub k_factor: f64,
}

/// Severity of a sheet-metal DFM diagnostic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DfmSeverity {
    Pass,
    Warn,
    Fail,
}

impl DfmSeverity {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Pass => "PASS",
            Self::Warn => "WARN",
            Self::Fail => "FAIL",
        }
    }
}

/// SendCutSend / Protolabs industrial sheet-metal DFM check finding.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SheetDfmFinding {
    pub code: String,
    pub severity: DfmSeverity,
    pub feature: String,
    pub message: String,
    pub measured_mm: f64,
    pub limit_mm: f64,
}

/// Full flat-pattern unfold geometry, physical metrics, and DFM audit report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SheetUnfoldReport {
    pub name: String,
    pub material: SheetMaterial,
    pub thickness_mm: f64,
    pub k_factor: f64,
    /// Closed CCW outer laser-cut contour normalized so its AABB starts at `(0, 0)` (mm).
    pub outer_contour: Vec<[f64; 2]>,
    /// Circular laser-cut cutouts in normalized flat-pattern coordinates (mm).
    pub holes: Vec<FlatHole>,
    /// Press-brake bend centerlines in normalized flat-pattern coordinates (mm).
    pub bend_lines: Vec<FlatBendLine>,
    /// Overall flat pattern bounding width along X (mm).
    pub flat_width_mm: f64,
    /// Overall flat pattern bounding length along Y (mm).
    pub flat_length_mm: f64,
    /// Total developed length along the primary bent axis (mm).
    pub developed_length_mm: f64,
    /// Net flat material surface area excluding holes and bend reliefs (mm²).
    pub flat_area_mm2: f64,
    /// Net finished part mass in grams.
    pub mass_g: f64,
    /// Industrial DFM diagnostics.
    pub findings: Vec<SheetDfmFinding>,
    /// `true` iff zero `DfmSeverity::Fail` findings were raised.
    pub dfm_passed: bool,
    pub dfm_fail_count: usize,
    pub dfm_warn_count: usize,
}

#[derive(Clone)]
struct ResolvedFlange {
    spec: SheetFlange,
    edge_len: f64,
    ba: f64,
    ossb: f64,
    bd: f64,
    r_neutral: f64,
    /// Outward flat extension past the base outside mold line (`length_mm - bd`).
    ext: f64,
    /// Unclamped 2D flat rectangle `[min_x, min_y, max_x, max_y]` in base-relative space.
    raw_rect: [f64; 4],
    /// Span `[s0, s1]` along the edge in CCW direction, clamped to `[0, edge_len]`.
    ccw_s0: f64,
    ccw_s1: f64,
    /// Span start in increasing axis coordinate (`x` for Top/Bottom, `y` for Left/Right).
    axis_start: f64,
}

/// Analytically unfold a parametric sheet-metal part into an exact flat pattern with bend-relief
/// notches, circular cutouts, bend centerlines, mass calculation, and SendCutSend-grade DFM audit.
pub fn unfold_sheet_metal(spec: &SheetPartSpec) -> SheetUnfoldReport {
    let t = spec.thickness_mm.max(0.1);
    let k = spec.effective_k_factor().clamp(0.10, 0.90);
    let w = spec.base_width_mm.max(1.0);
    let h = spec.base_length_mm.max(1.0);

    let mut findings: Vec<SheetDfmFinding> = Vec::new();
    let mut resolved: Vec<ResolvedFlange> = Vec::with_capacity(spec.flanges.len());

    // 1. Resolve bend math & per-flange DFM checks
    for fl in &spec.flanges {
        let angle = fl.bend_angle_deg.clamp(1.0, 175.0);
        let r_in = fl.inner_radius_mm.max(0.0);
        let r_neutral = neutral_axis_radius_mm(r_in, t, k);
        let ba = bend_allowance_mm(angle, r_in, t, k);
        let ossb = outside_setback_mm(angle, r_in, t);
        let bd = bend_deduction_mm(angle, r_in, t, k);
        let ext = fl.length_mm - bd;

        let edge_len = match fl.attached_edge {
            FlangeEdge::Bottom | FlangeEdge::Top => w,
            FlangeEdge::Left | FlangeEdge::Right => h,
        };

        let raw_span_half = fl.width_mm.max(0.1) * 0.5;
        let edge_mid = edge_len * 0.5;
        let raw_s0 = edge_mid - raw_span_half;
        let raw_s1 = edge_mid + raw_span_half;

        // Unclamped flat rectangle for overlap detection
        let ext_pos = ext.max(0.1);
        let raw_rect = match fl.attached_edge {
            FlangeEdge::Bottom => [raw_s0, -ext_pos, raw_s1, 0.0],
            FlangeEdge::Top => [raw_s0, h, raw_s1, h + ext_pos],
            FlangeEdge::Left => [-ext_pos, raw_s0, 0.0, raw_s1],
            FlangeEdge::Right => [w, raw_s0, w + ext_pos, raw_s1],
        };

        let clamped_w = fl.width_mm.clamp(0.5, edge_len);
        let ccw_s0 = (0.5 * (edge_len - clamped_w)).max(0.0);
        let ccw_s1 = (0.5 * (edge_len + clamped_w)).min(edge_len);
        let axis_start = 0.5 * (edge_len - clamped_w);
        let is_partial = fl.width_mm < edge_len - 1e-3;

        // DFM Rule 1: Minimum inside bend radius
        let min_r = spec.material.min_bend_radius_mm(t);
        if r_in + 1e-6 < min_r {
            findings.push(SheetDfmFinding {
                code: "MIN_BEND_RADIUS".into(),
                severity: DfmSeverity::Fail,
                feature: fl.name.clone(),
                message: format!(
                    "Inside bend radius {:.2} mm is below {:.2} mm minimum ({:.1}xT) for {} — cracking risk.",
                    r_in,
                    min_r,
                    spec.material.min_bend_radius_factor(),
                    spec.material.name()
                ),
                measured_mm: r_in,
                limit_mm: min_r,
            });
        }

        // DFM Rule 2: Minimum flange length for press-brake die support
        let min_flange = (4.0 * t + r_in).max(12.7);
        if fl.length_mm + 1e-6 < min_flange {
            findings.push(SheetDfmFinding {
                code: "MIN_FLANGE_LENGTH".into(),
                severity: DfmSeverity::Fail,
                feature: fl.name.clone(),
                message: format!(
                    "Flange length {:.2} mm is shorter than press-brake minimum {:.2} mm (max(4T+R, 12.7 mm)).",
                    fl.length_mm, min_flange
                ),
                measured_mm: fl.length_mm,
                limit_mm: min_flange,
            });
        }

        // DFM Rule 5: Corner bend relief on partial-width flanges
        if is_partial {
            let min_rw = t;
            let min_rd = r_in + t;
            if fl.relief_width_mm <= 1e-6 || fl.relief_depth_mm <= 1e-6 {
                findings.push(SheetDfmFinding {
                    code: "BEND_RELIEF_MISSING".into(),
                    severity: DfmSeverity::Fail,
                    feature: fl.name.clone(),
                    message: format!(
                        "Partial-width flange ({:.1} mm on {:.1} mm edge) is missing corner bend reliefs (require width >= {:.2} mm, depth >= {:.2} mm).",
                        fl.width_mm, edge_len, min_rw, min_rd
                    ),
                    measured_mm: fl.relief_width_mm.min(fl.relief_depth_mm),
                    limit_mm: min_rw.min(min_rd),
                });
            } else {
                if fl.relief_width_mm + 1e-6 < min_rw {
                    findings.push(SheetDfmFinding {
                        code: "BEND_RELIEF_WIDTH".into(),
                        severity: DfmSeverity::Warn,
                        feature: fl.name.clone(),
                        message: format!(
                            "Bend relief width {:.2} mm is below recommended 1.0T ({:.2} mm).",
                            fl.relief_width_mm, min_rw
                        ),
                        measured_mm: fl.relief_width_mm,
                        limit_mm: min_rw,
                    });
                }
                if fl.relief_depth_mm + 1e-6 < min_rd {
                    findings.push(SheetDfmFinding {
                        code: "BEND_RELIEF_DEPTH".into(),
                        severity: DfmSeverity::Warn,
                        feature: fl.name.clone(),
                        message: format!(
                            "Bend relief depth {:.2} mm is below recommended R+T ({:.2} mm) — corner tearing risk.",
                            fl.relief_depth_mm, min_rd
                        ),
                        measured_mm: fl.relief_depth_mm,
                        limit_mm: min_rd,
                    });
                }
            }
        }

        resolved.push(ResolvedFlange {
            spec: fl.clone(),
            edge_len,
            ba,
            ossb,
            bd,
            r_neutral,
            ext,
            raw_rect,
            ccw_s0,
            ccw_s1,
            axis_start,
        });
    }

    // 2. DFM Rule 6: Flat-pattern self-overlap checks between unfolded flanges
    for i in 0..resolved.len() {
        for j in (i + 1)..resolved.len() {
            let a = &resolved[i];
            let b = &resolved[j];

            // (a) Direct 2D unfolded flange rectangle overlap (same edge or overhanging corners)
            let ov_x = a.raw_rect[2].min(b.raw_rect[2]) - a.raw_rect[0].max(b.raw_rect[0]);
            let ov_y = a.raw_rect[3].min(b.raw_rect[3]) - a.raw_rect[1].max(b.raw_rect[1]);
            if ov_x > 1e-3 && ov_y > 1e-3 {
                findings.push(SheetDfmFinding {
                    code: "FLAT_SELF_OVERLAP".into(),
                    severity: DfmSeverity::Fail,
                    feature: format!("{} / {}", a.spec.name, b.spec.name),
                    message: format!(
                        "Unfolded flanges `{}` and `{}` overlap in flat pattern by {:.2} x {:.2} mm.",
                        a.spec.name, b.spec.name, ov_x, ov_y
                    ),
                    measured_mm: ov_x.min(ov_y),
                    limit_mm: 0.0,
                });
            }

            // (b) Opposite-edge bend zones colliding inside a too-narrow base web
            let opposite_span =
                match (a.spec.attached_edge, b.spec.attached_edge) {
                    (FlangeEdge::Left, FlangeEdge::Right)
                    | (FlangeEdge::Right, FlangeEdge::Left) => Some(w),
                    (FlangeEdge::Top, FlangeEdge::Bottom)
                    | (FlangeEdge::Bottom, FlangeEdge::Top) => Some(h),
                    _ => None,
                };
            if let Some(span) = opposite_span {
                let req = a.ossb + b.ossb;
                if span < req - 1e-4 {
                    findings.push(SheetDfmFinding {
                        code: "FLAT_SELF_OVERLAP".into(),
                        severity: DfmSeverity::Fail,
                        feature: format!("{} / {}", a.spec.name, b.spec.name),
                        message: format!(
                            "Opposite bend zones `{}` and `{}` collide inside base web ({:.2} mm < {:.2} mm combined OSSB).",
                            a.spec.name, b.spec.name, span, req
                        ),
                        measured_mm: span,
                        limit_mm: req,
                    });
                }
            }
        }
    }

    // 3. Pick primary flange per edge for clean outer contour construction
    let mut primary_by_edge: HashMap<FlangeEdge, usize> = HashMap::new();
    for (idx, rf) in resolved.iter().enumerate() {
        primary_by_edge.entry(rf.spec.attached_edge).or_insert(idx);
    }

    let edge_reaches_start = |edge: FlangeEdge| -> Option<usize> {
        let &idx = primary_by_edge.get(&edge)?;
        if resolved[idx].ccw_s0 <= 1e-4 {
            Some(idx)
        } else {
            None
        }
    };
    let edge_reaches_end = |edge: FlangeEdge| -> Option<usize> {
        let &idx = primary_by_edge.get(&edge)?;
        if resolved[idx].ccw_s1 >= resolved[idx].edge_len - 1e-4 {
            Some(idx)
        } else {
            None
        }
    };

    // Map edge local CCW coordinates `(s, out)` -> base-relative `(x, y)`
    let edge_to_xy = |edge: FlangeEdge, s: f64, out: f64| -> [f64; 2] {
        match edge {
            FlangeEdge::Bottom => [s, -out],
            FlangeEdge::Right => [w + out, s],
            FlangeEdge::Top => [w - s, h + out],
            FlangeEdge::Left => [-out, h - s],
        }
    };

    let ordered_edges = [
        FlangeEdge::Bottom,
        FlangeEdge::Right,
        FlangeEdge::Top,
        FlangeEdge::Left,
    ];

    // Precompute corner notch insets when two adjacent full-width flanges meet at a shared base corner.
    // Corner i connects ordered_edges[(i + 3) % 4] (end) with ordered_edges[i] (start).
    let mut corner_start_inset = [0.0_f64; 4];
    let mut corner_end_inset = [0.0_f64; 4];
    for i in 0..4 {
        let prev_e = ordered_edges[(i + 3) % 4];
        let curr_e = ordered_edges[i];
        if let (Some(prev_idx), Some(curr_idx)) =
            (edge_reaches_end(prev_e), edge_reaches_start(curr_e))
        {
            let prev_rf = &resolved[prev_idx];
            let curr_rf = &resolved[curr_idx];
            // Inset prev flange's end by curr's bend setback, and curr flange's start by prev's bend setback.
            let prev_end = curr_rf.ossb.min(prev_rf.edge_len * 0.25);
            let curr_start = prev_rf.ossb.min(curr_rf.edge_len * 0.25);
            corner_end_inset[(i + 3) % 4] = prev_end;
            corner_start_inset[i] = curr_start;
        }
    }

    // 4. Construct exact closed CCW outer contour polygon with bend-relief notches
    let mut raw_contour: Vec<[f64; 2]> = Vec::with_capacity(32);
    for (ei, &edge) in ordered_edges.iter().enumerate() {
        let edge_len = match edge {
            FlangeEdge::Bottom | FlangeEdge::Top => w,
            FlangeEdge::Left | FlangeEdge::Right => h,
        };
        let Some(&idx) = primary_by_edge.get(&edge) else {
            raw_contour.push(edge_to_xy(edge, 0.0, 0.0));
            raw_contour.push(edge_to_xy(edge, edge_len, 0.0));
            continue;
        };
        let rf = &resolved[idx];
        let ext = rf.ext.max(0.5);
        let s0 = rf.ccw_s0.max(corner_start_inset[ei]);
        let s1 = rf.ccw_s1.min(edge_len - corner_end_inset[ei]);

        // Start corner of edge
        if corner_start_inset[ei] > 1e-4 {
            // Shared box corner notch: start right at the notch inner corner
            let prev_e = ordered_edges[(ei + 3) % 4];
            let prev_idx = primary_by_edge[&prev_e];
            let prev_inset_into_this = resolved[prev_idx].ossb.min(edge_len * 0.25);
            let this_inset_into_prev = rf.ossb.min(resolved[prev_idx].edge_len * 0.25);
            raw_contour.push(edge_to_xy(
                edge,
                prev_inset_into_this,
                -this_inset_into_prev,
            ));
        } else if s0 > 1e-4 {
            raw_contour.push(edge_to_xy(edge, 0.0, 0.0));
            let rw = rf.spec.relief_width_mm.max(0.0).min(s0);
            let rd = rf.spec.relief_depth_mm.max(0.0).min(0.45 * w.min(h));
            if rw > 1e-4 && rd > 1e-4 {
                raw_contour.push(edge_to_xy(edge, s0 - rw, 0.0));
                raw_contour.push(edge_to_xy(edge, s0 - rw, -rd));
                raw_contour.push(edge_to_xy(edge, s0, -rd));
            } else {
                raw_contour.push(edge_to_xy(edge, s0, 0.0));
            }
        } else {
            raw_contour.push(edge_to_xy(edge, 0.0, 0.0));
        }

        // Flange outer tip segment
        raw_contour.push(edge_to_xy(edge, s0, ext));
        raw_contour.push(edge_to_xy(edge, s1, ext));

        // End corner of edge
        if corner_end_inset[ei] > 1e-4 {
            let next_e = ordered_edges[(ei + 1) % 4];
            let next_idx = primary_by_edge[&next_e];
            let this_inset = rf.ossb.min(resolved[next_idx].edge_len * 0.25);
            raw_contour.push(edge_to_xy(edge, s1, -this_inset));
        } else if s1 < edge_len - 1e-4 {
            let rw = rf.spec.relief_width_mm.max(0.0).min(edge_len - s1);
            let rd = rf.spec.relief_depth_mm.max(0.0).min(0.45 * w.min(h));
            if rw > 1e-4 && rd > 1e-4 {
                raw_contour.push(edge_to_xy(edge, s1, -rd));
                raw_contour.push(edge_to_xy(edge, s1 + rw, -rd));
                raw_contour.push(edge_to_xy(edge, s1 + rw, 0.0));
            } else {
                raw_contour.push(edge_to_xy(edge, s1, 0.0));
            }
            raw_contour.push(edge_to_xy(edge, edge_len, 0.0));
        } else {
            raw_contour.push(edge_to_xy(edge, edge_len, 0.0));
        }
    }

    let raw_contour = clean_polygon(&raw_contour);

    // 5. Build bend centerlines & flat holes in base-relative coordinates
    let mut raw_bends: Vec<FlatBendLine> = Vec::with_capacity(resolved.len());
    for (idx, rf) in resolved.iter().enumerate() {
        let ei = match rf.spec.attached_edge {
            FlangeEdge::Bottom => 0,
            FlangeEdge::Right => 1,
            FlangeEdge::Top => 2,
            FlangeEdge::Left => 3,
        };
        let is_primary = primary_by_edge.get(&rf.spec.attached_edge).copied() == Some(idx);
        let s0 = if is_primary {
            rf.ccw_s0.max(corner_start_inset[ei])
        } else {
            rf.ccw_s0
        };
        let s1 = if is_primary {
            rf.ccw_s1.min(rf.edge_len - corner_end_inset[ei])
        } else {
            rf.ccw_s1
        };
        // Bend centerline sits at out = -BD / 2 (inside the outside mold line by BD/2)
        let bend_out = -0.5 * rf.bd;
        let start_xy = edge_to_xy(rf.spec.attached_edge, s0, bend_out);
        let end_xy = edge_to_xy(rf.spec.attached_edge, s1, bend_out);
        raw_bends.push(FlatBendLine {
            flange_name: rf.spec.name.clone(),
            edge: rf.spec.attached_edge,
            start_xy,
            end_xy,
            direction: rf.spec.direction,
            angle_deg: rf.spec.bend_angle_deg,
            inner_radius_mm: rf.spec.inner_radius_mm,
            bend_allowance_mm: rf.ba,
            outside_setback_mm: rf.ossb,
            bend_deduction_mm: rf.bd,
            neutral_axis_radius_mm: rf.r_neutral,
            k_factor: k,
        });
    }

    let mut raw_holes: Vec<FlatHole> = Vec::new();
    for hole in &spec.base_holes {
        raw_holes.push(FlatHole {
            name: hole.name.clone(),
            source_region: "base".into(),
            center_xy: hole.center_xy,
            diameter_mm: hole.diameter_mm,
        });
    }
    for rf in &resolved {
        for hole in &rf.spec.holes {
            let [u, v] = hole.center_xy;
            let flat_xy = match rf.spec.attached_edge {
                FlangeEdge::Bottom => [rf.axis_start + u, rf.bd - v],
                FlangeEdge::Top => [rf.axis_start + u, h - rf.bd + v],
                FlangeEdge::Left => [rf.bd - v, rf.axis_start + u],
                FlangeEdge::Right => [w - rf.bd + v, rf.axis_start + u],
            };
            raw_holes.push(FlatHole {
                name: hole.name.clone(),
                source_region: rf.spec.name.clone(),
                center_xy: flat_xy,
                diameter_mm: hole.diameter_mm,
            });
        }
    }

    // 6. DFM Rules 3 & 4: Hole diameter and hole-edge-to-bend-line distortion clearance
    let min_hole_d = spec.material.min_hole_diam_mm(t);
    for hole in &raw_holes {
        if hole.diameter_mm + 1e-6 < min_hole_d {
            findings.push(SheetDfmFinding {
                code: "MIN_HOLE_DIAMETER".into(),
                severity: DfmSeverity::Fail,
                feature: hole.name.clone(),
                message: format!(
                    "Hole `{}` diameter {:.2} mm is below {:.2} mm laser-piercing minimum ({:.1}xT) for {}.",
                    hole.name,
                    hole.diameter_mm,
                    min_hole_d,
                    spec.material.min_hole_diam_factor(),
                    spec.material.name()
                ),
                measured_mm: hole.diameter_mm,
                limit_mm: min_hole_d,
            });
        }

        let hole_r = hole.diameter_mm * 0.5;
        for bend in &raw_bends {
            let min_dist = 2.5 * t + bend.inner_radius_mm;
            let center_dist =
                point_to_segment_distance_2d(hole.center_xy, bend.start_xy, bend.end_xy);
            let edge_dist = center_dist - hole_r;
            if edge_dist + 1e-6 < min_dist {
                findings.push(SheetDfmFinding {
                    code: "HOLE_TO_BEND_DIST".into(),
                    severity: DfmSeverity::Fail,
                    feature: format!("{} -> {}", hole.name, bend.flange_name),
                    message: format!(
                        "Hole `{}` edge is {:.2} mm from bend `{}` (< {:.2} mm minimum 2.5T+R) — hole will distort during bending.",
                        hole.name, edge_dist, bend.flange_name, min_dist
                    ),
                    measured_mm: edge_dist,
                    limit_mm: min_dist,
                });
            }
        }
    }

    // 7. Normalize entire flat pattern so its bounding box starts at (0.0, 0.0)
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &[px, py] in &raw_contour {
        min_x = min_x.min(px);
        min_y = min_y.min(py);
        max_x = max_x.max(px);
        max_y = max_y.max(py);
    }
    if !min_x.is_finite() {
        min_x = 0.0;
        min_y = 0.0;
        max_x = w;
        max_y = h;
    }

    let outer_contour: Vec<[f64; 2]> = raw_contour
        .into_iter()
        .map(|[px, py]| [px - min_x, py - min_y])
        .collect();
    let holes: Vec<FlatHole> = raw_holes
        .into_iter()
        .map(|mut fh| {
            fh.center_xy = [fh.center_xy[0] - min_x, fh.center_xy[1] - min_y];
            fh
        })
        .collect();
    let bend_lines: Vec<FlatBendLine> = raw_bends
        .into_iter()
        .map(|mut bl| {
            bl.start_xy = [bl.start_xy[0] - min_x, bl.start_xy[1] - min_y];
            bl.end_xy = [bl.end_xy[0] - min_x, bl.end_xy[1] - min_y];
            bl
        })
        .collect();

    let flat_width_mm = (max_x - min_x).max(0.0);
    let flat_length_mm = (max_y - min_y).max(0.0);

    let has_x_bends = bend_lines
        .iter()
        .any(|b| matches!(b.edge, FlangeEdge::Left | FlangeEdge::Right));
    let has_y_bends = bend_lines
        .iter()
        .any(|b| matches!(b.edge, FlangeEdge::Top | FlangeEdge::Bottom));
    let developed_length_mm = match (has_x_bends, has_y_bends) {
        (true, false) => flat_width_mm,
        (false, true) => flat_length_mm,
        _ => flat_width_mm.max(flat_length_mm),
    };

    let outer_area = polygon_signed_area(&outer_contour).abs();
    let hole_area: f64 = holes
        .iter()
        .map(|fh| {
            let r = (fh.diameter_mm * 0.5).max(0.0);
            PI * r * r
        })
        .sum();
    let flat_area_mm2 = (outer_area - hole_area).max(0.0);
    // volume (mm³) = area (mm²) * t (mm); 1 cm³ = 1000 mm³
    let mass_g = (flat_area_mm2 * t / 1000.0) * spec.material.density_g_cm3();

    let dfm_fail_count = findings
        .iter()
        .filter(|f| f.severity == DfmSeverity::Fail)
        .count();
    let dfm_warn_count = findings
        .iter()
        .filter(|f| f.severity == DfmSeverity::Warn)
        .count();
    let dfm_passed = dfm_fail_count == 0;

    SheetUnfoldReport {
        name: spec.name.clone(),
        material: spec.material,
        thickness_mm: t,
        k_factor: k,
        outer_contour,
        holes,
        bend_lines,
        flat_width_mm,
        flat_length_mm,
        developed_length_mm,
        flat_area_mm2,
        mass_g,
        findings,
        dfm_passed,
        dfm_fail_count,
        dfm_warn_count,
    }
}

/// Build an exact [`SheetPartSpec`] directly from a declarative `.parts` [`parts_lang::SheetDecl`]
/// (`sheet_bracket(...)` / `sheet_flange(...)`), preserving width, base length, flange height,
/// thickness, inside bend radius, bend angle, K-factor, U-channel vs L-bracket topology, and
/// material alloy while placing SendCutSend-DFM-safe mounting holes.
pub fn sheet_spec_from_decl(name: &str, decl: &parts_lang::SheetDecl) -> SheetPartSpec {
    let material = SheetMaterial::from_name(&decl.material).unwrap_or(SheetMaterial::Al5052H32);
    let t = f64::from(decl.thickness_mm).max(0.2);
    let k_override = {
        let k = f64::from(decl.k_factor);
        if k.is_finite() && (0.10..=0.90).contains(&k) {
            Some(k)
        } else {
            None
        }
    };
    let k = k_override.unwrap_or_else(|| material.default_k_factor());
    let w = f64::from(decl.width_mm).max(10.0);
    let base_l = f64::from(decl.base_length_mm).max(10.0);
    let flange_h = f64::from(decl.flange_height_mm).max(4.0);
    let bend_r = f64::from(decl.bend_radius_mm).max(0.0);
    let angle = f64::from(decl.bend_angle_deg).clamp(1.0, 175.0);
    let bd = bend_deduction_mm(angle, bend_r, t, k);

    let spec_name = if decl.part_name.trim().is_empty() {
        name.to_string()
    } else if name.trim().is_empty() || name == decl.part_name {
        decl.part_name.clone()
    } else {
        format!("{name}_{}", decl.part_name)
    };

    // Place DFM-safe M4 (or >= 1.25x min laser hole) mounting holes respecting 2.5T + R bend offset.
    let hole_d = 4.4_f64.max(material.min_hole_diam_mm(t) * 1.25);
    let hole_r = 0.5 * hole_d;
    let min_bend_clear = 2.5 * t + bend_r + hole_r + 1.0;
    let edge_clear = (2.0 * t + hole_r).max(4.5);

    let base_holes = if decl.u_channel {
        // U-channel has bends on both Bottom (y = 0.5*bd) and Top (y = base_l - 0.5*bd).
        let center_y = 0.5 * base_l;
        let dist_to_bend = center_y - 0.5 * bd;
        if dist_to_bend >= min_bend_clear && w >= 2.0 * edge_clear {
            if w >= 36.0 {
                let inset_x = (w * 0.25).max(edge_clear).min(w * 0.35);
                vec![
                    SheetHole {
                        name: "base_mount_l".into(),
                        center_xy: [inset_x, center_y],
                        diameter_mm: hole_d,
                    },
                    SheetHole {
                        name: "base_mount_r".into(),
                        center_xy: [w - inset_x, center_y],
                        diameter_mm: hole_d,
                    },
                ]
            } else {
                vec![SheetHole {
                    name: "base_mount_c".into(),
                    center_xy: [0.5 * w, center_y],
                    diameter_mm: hole_d,
                }]
            }
        } else {
            Vec::new()
        }
    } else {
        // L-bracket has a single bend along Top (`y = base_l - 0.5*bd`).
        let max_y = base_l - 0.5 * bd - min_bend_clear;
        if max_y >= edge_clear && w >= 2.0 * edge_clear {
            let hole_y = (0.42 * base_l).clamp(edge_clear, max_y);
            if w >= 36.0 {
                let inset_x = (w * 0.25).max(edge_clear).min(w * 0.35);
                vec![
                    SheetHole {
                        name: "base_mount_l".into(),
                        center_xy: [inset_x, hole_y],
                        diameter_mm: hole_d,
                    },
                    SheetHole {
                        name: "base_mount_r".into(),
                        center_xy: [w - inset_x, hole_y],
                        diameter_mm: hole_d,
                    },
                ]
            } else {
                vec![SheetHole {
                    name: "base_mount_c".into(),
                    center_xy: [0.5 * w, hole_y],
                    diameter_mm: hole_d,
                }]
            }
        } else {
            Vec::new()
        }
    };

    // Flange holes: flat distance from bend line is `v - 0.5 * bd`, so `v >= 0.5*bd + min_bend_clear`.
    let make_flange_holes = |prefix: &str| -> Vec<SheetHole> {
        let min_v = 0.5 * bd + min_bend_clear;
        let max_v = flange_h - edge_clear;
        if max_v < min_v || w < 2.0 * edge_clear {
            return Vec::new();
        }
        let v = (0.5 * (min_v + max_v)).clamp(min_v, max_v);
        if w >= 36.0 {
            let inset_u = (w * 0.25).max(edge_clear).min(w * 0.35);
            vec![
                SheetHole {
                    name: format!("{prefix}_l"),
                    center_xy: [inset_u, v],
                    diameter_mm: hole_d,
                },
                SheetHole {
                    name: format!("{prefix}_r"),
                    center_xy: [w - inset_u, v],
                    diameter_mm: hole_d,
                },
            ]
        } else {
            vec![SheetHole {
                name: format!("{prefix}_c"),
                center_xy: [0.5 * w, v],
                diameter_mm: hole_d,
            }]
        }
    };

    let relief_w = t.max(1.5);
    let relief_d = (bend_r + t).max(3.0);

    let flanges = if decl.u_channel {
        vec![
            SheetFlange {
                name: "flange_front".into(),
                length_mm: flange_h,
                width_mm: w,
                bend_angle_deg: angle,
                inner_radius_mm: bend_r,
                direction: BendDirection::Up,
                attached_edge: FlangeEdge::Bottom,
                relief_width_mm: relief_w,
                relief_depth_mm: relief_d,
                holes: make_flange_holes("flange_front_hole"),
            },
            SheetFlange {
                name: "flange_rear".into(),
                length_mm: flange_h,
                width_mm: w,
                bend_angle_deg: angle,
                inner_radius_mm: bend_r,
                direction: BendDirection::Up,
                attached_edge: FlangeEdge::Top,
                relief_width_mm: relief_w,
                relief_depth_mm: relief_d,
                holes: make_flange_holes("flange_rear_hole"),
            },
        ]
    } else {
        vec![SheetFlange {
            name: "flange_top".into(),
            length_mm: flange_h,
            width_mm: w,
            bend_angle_deg: angle,
            inner_radius_mm: bend_r,
            direction: BendDirection::Up,
            attached_edge: FlangeEdge::Top,
            relief_width_mm: relief_w,
            relief_depth_mm: relief_d,
            holes: make_flange_holes("flange_hole"),
        }]
    };

    SheetPartSpec {
        name: spec_name,
        material,
        thickness_mm: t,
        k_factor_override: k_override,
        base_width_mm: w,
        base_length_mm: base_l,
        base_holes,
        flanges,
    }
}

/// Synthesize a realistic, SendCutSend-DFM-compliant sheet-metal bracket/chassis specification
/// inferred from `model_name` and `mesh.bounds`, enabling `parts unfold` on any `.parts` file.
pub fn default_sheet_spec_for_scene(model_name: &str, mesh: &SceneMesh) -> SheetPartSpec {
    let lower = format!(
        "{} {}",
        model_name.to_ascii_lowercase(),
        mesh.name.to_ascii_lowercase()
    );
    let sz = mesh.bounds.size();
    let raw_w = f64::from(sz.x).clamp(48.0, 220.0);
    let raw_l = f64::from(sz.y).clamp(40.0, 180.0);
    let raw_h = f64::from(sz.z).clamp(18.0, 75.0);

    let t = 2.0_f64;
    let r = 2.5_f64; // Al5052-H32 SendCutSend shop bend radius (1.25 * T >= 1.0 * T)
    let flange_len = raw_h.clamp(22.0, 48.0);

    if lower.contains("enclosure") || lower.contains("esp32") || lower.contains("box") {
        // 4-flange electronics chassis tray with PCB mounting holes
        let bw = raw_w.max(76.0);
        let bl = raw_l.max(54.0);
        let fl = raw_h.clamp(20.0, 32.0);
        let inset_x = 16.0_f64.min(bw * 0.25);
        let inset_y = 14.0_f64.min(bl * 0.25);
        SheetPartSpec {
            name: format!("{model_name}_chassis"),
            material: SheetMaterial::Al5052H32,
            thickness_mm: t,
            k_factor_override: None,
            base_width_mm: bw,
            base_length_mm: bl,
            base_holes: vec![
                SheetHole {
                    name: "pcb_fl".into(),
                    center_xy: [inset_x, inset_y],
                    diameter_mm: 3.4,
                },
                SheetHole {
                    name: "pcb_fr".into(),
                    center_xy: [bw - inset_x, inset_y],
                    diameter_mm: 3.4,
                },
                SheetHole {
                    name: "pcb_rl".into(),
                    center_xy: [inset_x, bl - inset_y],
                    diameter_mm: 3.4,
                },
                SheetHole {
                    name: "pcb_rr".into(),
                    center_xy: [bw - inset_x, bl - inset_y],
                    diameter_mm: 3.4,
                },
            ],
            flanges: vec![
                SheetFlange {
                    name: "wall_left".into(),
                    length_mm: fl,
                    width_mm: bl,
                    bend_angle_deg: 90.0,
                    inner_radius_mm: r,
                    direction: BendDirection::Up,
                    attached_edge: FlangeEdge::Left,
                    relief_width_mm: 2.5,
                    relief_depth_mm: 5.0,
                    holes: Vec::new(),
                },
                SheetFlange {
                    name: "wall_right".into(),
                    length_mm: fl,
                    width_mm: bl,
                    bend_angle_deg: 90.0,
                    inner_radius_mm: r,
                    direction: BendDirection::Up,
                    attached_edge: FlangeEdge::Right,
                    relief_width_mm: 2.5,
                    relief_depth_mm: 5.0,
                    holes: Vec::new(),
                },
                SheetFlange {
                    name: "wall_front".into(),
                    length_mm: fl,
                    width_mm: bw,
                    bend_angle_deg: 90.0,
                    inner_radius_mm: r,
                    direction: BendDirection::Up,
                    attached_edge: FlangeEdge::Bottom,
                    relief_width_mm: 2.5,
                    relief_depth_mm: 5.0,
                    holes: Vec::new(),
                },
                SheetFlange {
                    name: "wall_rear".into(),
                    length_mm: fl,
                    width_mm: bw,
                    bend_angle_deg: 90.0,
                    inner_radius_mm: r,
                    direction: BendDirection::Up,
                    attached_edge: FlangeEdge::Top,
                    relief_width_mm: 2.5,
                    relief_depth_mm: 5.0,
                    holes: Vec::new(),
                },
            ],
        }
    } else if lower.contains("servo") || lower.contains("bracket") {
        // U-channel servo mounting bracket with gusseted partial-width rear tab
        let bw = raw_w.max(64.0);
        let bl = raw_l.max(46.0);
        let fl = flange_len.max(26.0);
        let tab_w = (bw * 0.55).clamp(24.0, bw - 14.0);
        SheetPartSpec {
            name: format!("{model_name}_sheet_bracket"),
            material: SheetMaterial::Al5052H32,
            thickness_mm: t,
            k_factor_override: None,
            base_width_mm: bw,
            base_length_mm: bl,
            base_holes: vec![
                SheetHole {
                    name: "servo_mount_l".into(),
                    center_xy: [bw * 0.5 - 12.0, bl * 0.5],
                    diameter_mm: 4.4,
                },
                SheetHole {
                    name: "servo_mount_r".into(),
                    center_xy: [bw * 0.5 + 12.0, bl * 0.5],
                    diameter_mm: 4.4,
                },
            ],
            flanges: vec![
                SheetFlange {
                    name: "side_ear_left".into(),
                    length_mm: fl,
                    width_mm: bl,
                    bend_angle_deg: 90.0,
                    inner_radius_mm: r,
                    direction: BendDirection::Up,
                    attached_edge: FlangeEdge::Left,
                    relief_width_mm: 2.5,
                    relief_depth_mm: 5.0,
                    holes: vec![SheetHole {
                        name: "ear_l_bolt".into(),
                        center_xy: [bl * 0.5, fl - 9.0],
                        diameter_mm: 4.4,
                    }],
                },
                SheetFlange {
                    name: "side_ear_right".into(),
                    length_mm: fl,
                    width_mm: bl,
                    bend_angle_deg: 90.0,
                    inner_radius_mm: r,
                    direction: BendDirection::Up,
                    attached_edge: FlangeEdge::Right,
                    relief_width_mm: 2.5,
                    relief_depth_mm: 5.0,
                    holes: vec![SheetHole {
                        name: "ear_r_bolt".into(),
                        center_xy: [bl * 0.5, fl - 9.0],
                        diameter_mm: 4.4,
                    }],
                },
                SheetFlange {
                    name: "rear_gusset_tab".into(),
                    length_mm: 22.0,
                    width_mm: tab_w,
                    bend_angle_deg: 90.0,
                    inner_radius_mm: r,
                    direction: BendDirection::Down,
                    attached_edge: FlangeEdge::Top,
                    relief_width_mm: 2.5,
                    relief_depth_mm: 5.0,
                    holes: vec![SheetHole {
                        name: "tab_bolt".into(),
                        center_xy: [tab_w * 0.5, 14.5],
                        diameter_mm: 4.4,
                    }],
                },
            ],
        }
    } else {
        // Universal U-channel mounting bracket scaled to the scene bounding box
        let bw = raw_w.max(66.0);
        let bl = raw_l.max(44.0);
        let fl = flange_len.max(24.0);
        SheetPartSpec {
            name: format!("{model_name}_u_channel"),
            material: SheetMaterial::Al5052H32,
            thickness_mm: t,
            k_factor_override: None,
            base_width_mm: bw,
            base_length_mm: bl,
            base_holes: vec![
                SheetHole {
                    name: "base_mount_l".into(),
                    center_xy: [bw * 0.5 - 14.0, bl * 0.5],
                    diameter_mm: 4.5,
                },
                SheetHole {
                    name: "base_mount_r".into(),
                    center_xy: [bw * 0.5 + 14.0, bl * 0.5],
                    diameter_mm: 4.5,
                },
            ],
            flanges: vec![
                SheetFlange {
                    name: "flange_left".into(),
                    length_mm: fl,
                    width_mm: bl,
                    bend_angle_deg: 90.0,
                    inner_radius_mm: r,
                    direction: BendDirection::Up,
                    attached_edge: FlangeEdge::Left,
                    relief_width_mm: 2.5,
                    relief_depth_mm: 5.0,
                    holes: vec![SheetHole {
                        name: "flange_l_hole".into(),
                        center_xy: [bl * 0.5, fl - 8.5],
                        diameter_mm: 4.5,
                    }],
                },
                SheetFlange {
                    name: "flange_right".into(),
                    length_mm: fl,
                    width_mm: bl,
                    bend_angle_deg: 90.0,
                    inner_radius_mm: r,
                    direction: BendDirection::Up,
                    attached_edge: FlangeEdge::Right,
                    relief_width_mm: 2.5,
                    relief_depth_mm: 5.0,
                    holes: vec![SheetHole {
                        name: "flange_r_hole".into(),
                        center_xy: [bl * 0.5, fl - 8.5],
                        diameter_mm: 4.5,
                    }],
                },
            ],
        }
    }
}

// ============================================================================
// 2D Geometry Helpers
// ============================================================================

fn clean_polygon(pts: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut dedup: Vec<[f64; 2]> = Vec::with_capacity(pts.len());
    for &p in pts {
        if let Some(&prev) = dedup.last()
            && (p[0] - prev[0]).hypot(p[1] - prev[1]) < 1e-6
        {
            continue;
        }
        dedup.push(p);
    }
    while dedup.len() > 2 {
        let first = dedup[0];
        let last = *dedup.last().unwrap();
        if (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-6 {
            dedup.pop();
        } else {
            break;
        }
    }

    // Remove redundant strictly-collinear intermediate vertices so DXF has crisp minimal segments
    let mut simplified = dedup;
    let mut changed = true;
    while changed && simplified.len() > 3 {
        changed = false;
        let n = simplified.len();
        let mut next = Vec::with_capacity(n);
        for i in 0..n {
            let a = simplified[(i + n - 1) % n];
            let b = simplified[i];
            let c = simplified[(i + 1) % n];
            let abx = b[0] - a[0];
            let aby = b[1] - a[1];
            let bcx = c[0] - b[0];
            let bcy = c[1] - b[1];
            let cross = abx * bcy - aby * bcx;
            let dot = abx * bcx + aby * bcy;
            let len_ab = abx.hypot(aby);
            let len_bc = bcx.hypot(bcy);
            if len_ab > 1e-9 && len_bc > 1e-9 && cross.abs() < 1e-7 * len_ab * len_bc && dot > 0.0 {
                changed = true;
                continue;
            }
            next.push(b);
        }
        simplified = next;
    }

    if polygon_signed_area(&simplified) < 0.0 {
        simplified.reverse();
    }
    simplified
}

fn polygon_signed_area(pts: &[[f64; 2]]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * sum
}

fn point_to_segment_distance_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let len_sq = abx * abx + aby * aby;
    if len_sq < 1e-12 {
        return (p[0] - a[0]).hypot(p[1] - a[1]);
    }
    let t = (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len_sq).clamp(0.0, 1.0);
    let proj_x = a[0] + t * abx;
    let proj_y = a[1] + t * aby;
    (p[0] - proj_x).hypot(p[1] - proj_y)
}

#[cfg(test)]
mod decl_tests {
    use super::*;

    #[test]
    fn sheet_spec_from_decl_unfolds_l_bracket_and_u_channel_dfm_cleanly() {
        let l_decl = parts_lang::SheetDecl {
            part_name: "mount_l".into(),
            width_mm: 60.0,
            base_length_mm: 45.0,
            flange_height_mm: 35.0,
            thickness_mm: 2.0,
            bend_radius_mm: 2.5,
            bend_angle_deg: 90.0,
            k_factor: 0.40,
            material: "5052-H32".into(),
            u_channel: false,
            line: 5,
        };
        let l_spec = sheet_spec_from_decl("bracket", &l_decl);
        assert_eq!(l_spec.material, SheetMaterial::Al5052H32);
        assert_eq!(l_spec.flanges.len(), 1);
        assert!(!l_spec.base_holes.is_empty());
        let l_rep = unfold_sheet_metal(&l_spec);
        assert!(
            l_rep.dfm_passed,
            "L-bracket decl DFM findings: {:?}",
            l_rep.findings
        );
        assert_eq!(l_rep.bend_lines.len(), 1);
        assert!((l_rep.flat_width_mm - 60.0).abs() < 1e-3);

        let u_decl = parts_lang::SheetDecl {
            part_name: "channel_u".into(),
            width_mm: 50.0,
            base_length_mm: 40.0,
            flange_height_mm: 26.0,
            thickness_mm: 1.5,
            bend_radius_mm: 3.0, // >= 2.0T for 6061-T6
            bend_angle_deg: 90.0,
            k_factor: 0.42,
            material: "6061-T6".into(),
            u_channel: true,
            line: 9,
        };
        let u_spec = sheet_spec_from_decl("channel", &u_decl);
        assert_eq!(u_spec.material, SheetMaterial::Al6061T6);
        assert_eq!(u_spec.flanges.len(), 2);
        let u_rep = unfold_sheet_metal(&u_spec);
        assert!(
            u_rep.dfm_passed,
            "U-channel decl DFM findings: {:?}",
            u_rep.findings
        );
        assert_eq!(u_rep.bend_lines.len(), 2);
        assert!((u_rep.k_factor - 0.42).abs() < 1e-6);
    }
}
