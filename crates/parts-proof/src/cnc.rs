#![forbid(unsafe_code)]

//! CNC milling tool-accessibility & machinability DFM analyzer (3-axis, 3+2 indexed, 5-axis).
//!
//! Uses `parts_geom::MeshBvh` ray-casting (center + 4 tool-radius perimeter rays) along allowed
//! machining setup directions to detect:
//! - Unreachable faces and true interior undercuts (`Undercut`) with exact setup upgrade advice
//! - Sharp internal vertical corners (`SharpInternalCorner`, `R < 0.5 mm` or `< r_tool`)
//! - Deep narrow pockets exceeding endmill flute reach (`DeepPocketAspect`, `L/D > 4` warn, `> 6` fail)
//! - Thin metal/polymer walls below material machining stiffness floors (`ThinMetalWall`)
//! - ISO 286-1/2 machined hole/shaft fit verification (`Iso286FitViolation`)

use crate::iso286::{Iso286FitResult, evaluate_iso286_fit, parse_iso286_fit};
use crate::{CheckItem, DiagnosticCode, EvidenceKind, Severity};
use parts_geom::{Aabb, MeshBvh, PartKind, SceneMesh, SurfaceKind, Vec3, measure_part_min_wall};
use parts_lang::{ModelKind, PartDoc};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::f32::consts::PI;

/// Supported CNC milling machine kinematic configurations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CncMachineMode {
    /// Single top-down 3-axis setup (`+Z` spindle approach only).
    ThreeAxisTop,
    /// Two-setup 3-axis op with 180° vise flip (`+Z` and `-Z`).
    ThreeAxisFlip,
    /// 3+2 indexed machining across all 6 cardinal axes (`±X, ±Y, ±Z`).
    Indexed3Plus2,
    /// 5-axis continuous / multi-angle machining (hemispherical 32-direction ray fan + `-Z` flip).
    FiveAxisContinuous,
}

impl CncMachineMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ThreeAxisTop => "3-axis (+Z)",
            Self::ThreeAxisFlip => "3-axis flip (+Z/-Z)",
            Self::Indexed3Plus2 => "3+2 indexed (±X/±Y/±Z)",
            Self::FiveAxisContinuous => "5-axis continuous (32-ray fan)",
        }
    }
}

/// Stock material for CNC milling with minimum machinable wall thickness floors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CncMaterial {
    Aluminum6061,
    Aluminum7075,
    Stainless304,
    MildSteel1018,
    Brass360,
    DelrinAcetal,
}

impl CncMaterial {
    pub fn min_wall_mm(self) -> f32 {
        match self {
            Self::Aluminum6061 => 0.8,
            Self::Aluminum7075 => 0.8,
            Self::Stainless304 => 1.0,
            Self::MildSteel1018 => 0.8,
            Self::Brass360 => 0.5,
            Self::DelrinAcetal => 1.0,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Aluminum6061 => "Aluminum 6061-T6",
            Self::Aluminum7075 => "Aluminum 7075-T6",
            Self::Stainless304 => "Stainless 304",
            Self::MildSteel1018 => "Mild Steel 1018",
            Self::Brass360 => "Brass 360",
            Self::DelrinAcetal => "Delrin (Acetal)",
        }
    }
}

/// Single metric endmill specification.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EndmillSpec {
    pub diameter_mm: f32,
    pub normal_flute_mm: f32,
    pub long_reach_flute_mm: f32,
    pub is_ball: bool,
}

/// Standard metric flat & ball endmill tool library (`Ø2, Ø3, Ø4, Ø6, Ø8, Ø10, Ø12 mm`,
/// normal `4×D` and long-reach `6×D` flute lengths).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EndmillLibrary {
    pub tools: Vec<EndmillSpec>,
}

impl EndmillLibrary {
    pub fn standard() -> Self {
        const DIAMETERS: [f32; 7] = [2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 12.0];
        let mut tools = Vec::with_capacity(DIAMETERS.len() * 2);
        for &d in &DIAMETERS {
            tools.push(EndmillSpec {
                diameter_mm: d,
                normal_flute_mm: 4.0 * d,
                long_reach_flute_mm: 6.0 * d,
                is_ball: false,
            });
            tools.push(EndmillSpec {
                diameter_mm: d,
                normal_flute_mm: 4.0 * d,
                long_reach_flute_mm: 6.0 * d,
                is_ball: true,
            });
        }
        Self { tools }
    }

    /// Return the largest flat endmill whose diameter does not exceed `max_diameter_mm`.
    pub fn largest_flat_fitting(&self, max_diameter_mm: f32) -> Option<EndmillSpec> {
        self.tools
            .iter()
            .copied()
            .filter(|t| !t.is_ball && t.diameter_mm <= max_diameter_mm + 1e-3)
            .max_by(|a, b| a.diameter_mm.total_cmp(&b.diameter_mm))
    }

    /// Return the smallest flat endmill available in the library at or above `min_d`.
    pub fn smallest_flat_at_least(&self, min_d: f32) -> Option<EndmillSpec> {
        self.tools
            .iter()
            .copied()
            .filter(|t| !t.is_ball && t.diameter_mm >= min_d - 1e-3)
            .min_by(|a, b| a.diameter_mm.total_cmp(&b.diameter_mm))
    }
}

impl Default for EndmillLibrary {
    fn default() -> Self {
        Self::standard()
    }
}

/// Configuration for CNC DFM analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CncDfmConfig {
    pub mode: CncMachineMode,
    pub material: CncMaterial,
    pub min_tool_diameter_mm: f32,
    pub max_pocket_ld_ratio: f32,
    /// Declared ISO 286 machined fits as `(face_or_label, nominal_mm, fit_spec)` e.g. `("housing.seat", 20.0, "H7/g6")`.
    pub iso286_fits: Vec<(String, f64, String)>,
}

impl Default for CncDfmConfig {
    fn default() -> Self {
        Self {
            mode: CncMachineMode::ThreeAxisTop,
            material: CncMaterial::Aluminum6061,
            min_tool_diameter_mm: 3.0,
            max_pocket_ld_ratio: 6.0,
            iso286_fits: Vec::new(),
        }
    }
}

/// Categories of CNC DFM diagnostic findings.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CncFindingKind {
    Undercut,
    SharpInternalCorner,
    DeepPocketAspect,
    ThinMetalWall,
    Iso286FitViolation,
    SetupCount,
}

/// Individual CNC machinability finding.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CncFinding {
    pub kind: CncFindingKind,
    pub severity: Severity,
    pub face: Option<String>,
    pub detail: String,
    pub measured: String,
    pub limit: String,
}

/// Complete CNC machinability DFM report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CncDfmReport {
    pub passed: bool,
    pub mode: CncMachineMode,
    pub recommended_setups: Vec<String>,
    pub accessible_face_pct: f32,
    pub undercut_faces: Vec<String>,
    pub min_internal_radius_mm: Option<f32>,
    pub max_pocket_ld_ratio: f32,
    pub min_wall_mm: f32,
    pub iso286_results: Vec<Iso286FitResult>,
    pub findings: Vec<CncFinding>,
    pub checks: Vec<CheckItem>,
}

#[derive(Debug, Clone, Copy)]
struct SetupDir {
    label: &'static str,
    dir: Vec3,
}

const SETUP_TOP: [SetupDir; 1] = [SetupDir {
    label: "+Z",
    dir: Vec3::Z,
}];

const SETUP_FLIP: [SetupDir; 2] = [
    SetupDir {
        label: "+Z",
        dir: Vec3::Z,
    },
    SetupDir {
        label: "-Z",
        dir: Vec3::new(0.0, 0.0, -1.0),
    },
];

const SETUP_3PLUS2: [SetupDir; 6] = [
    SetupDir {
        label: "+Z",
        dir: Vec3::Z,
    },
    SetupDir {
        label: "-Z",
        dir: Vec3::new(0.0, 0.0, -1.0),
    },
    SetupDir {
        label: "+X",
        dir: Vec3::X,
    },
    SetupDir {
        label: "-X",
        dir: Vec3::new(-1.0, 0.0, 0.0),
    },
    SetupDir {
        label: "+Y",
        dir: Vec3::Y,
    },
    SetupDir {
        label: "-Y",
        dir: Vec3::new(0.0, -1.0, 0.0),
    },
];

/// Generate a 32-direction upper-hemispherical Fibonacci fan (guaranteed to include `+Z` and low
/// grazing directions down to horizontal, plus `-Z` if flipped on trunnion).
fn five_axis_directions() -> Vec<(String, Vec3)> {
    let mut dirs = Vec::with_capacity(32);
    dirs.push(("+Z".to_string(), Vec3::Z));
    let golden_angle = PI * (3.0 - 5.0_f32.sqrt());
    let n = 31usize;
    for i in 0..n {
        // Uniformly cover upper hemisphere from polar angle ~12° down to 88° (z in [0.03, 0.98])
        let z = 1.0 - ((i as f32 + 0.5) / (n as f32)) * 0.97;
        let r = (1.0 - z * z).max(0.0).sqrt();
        let theta = golden_angle * (i as f32 + 1.0);
        let d = Vec3::new(r * theta.cos(), r * theta.sin(), z).normalize();
        let tilt_deg = z.clamp(-1.0, 1.0).acos().to_degrees();
        let az_deg = d.y.atan2(d.x).to_degrees().rem_euclid(360.0);
        dirs.push((format!("5X({tilt_deg:.0}°/{az_deg:.0}°)"), d));
    }
    dirs
}

fn allowed_setups(mode: CncMachineMode) -> Vec<(String, Vec3)> {
    match mode {
        CncMachineMode::ThreeAxisTop => SETUP_TOP
            .iter()
            .map(|s| (s.label.to_string(), s.dir))
            .collect(),
        CncMachineMode::ThreeAxisFlip => SETUP_FLIP
            .iter()
            .map(|s| (s.label.to_string(), s.dir))
            .collect(),
        CncMachineMode::Indexed3Plus2 => SETUP_3PLUS2
            .iter()
            .map(|s| (s.label.to_string(), s.dir))
            .collect(),
        CncMachineMode::FiveAxisContinuous => five_axis_directions(),
    }
}

/// Evaluate CNC tool accessibility, internal corner fillets, pocket L/D reach, thin walls,
/// and declared ISO 286-1/2 fits on all non-bought machined parts in `mesh`.
pub fn evaluate_cnc_dfm(doc: &PartDoc, mesh: &SceneMesh, cfg: &CncDfmConfig) -> CncDfmReport {
    let lib = EndmillLibrary::standard();
    let cal_label = format!("{} · {}", cfg.mode.as_str(), cfg.material.as_str());
    let r_tool = (cfg.min_tool_diameter_mm * 0.5).max(0.25);

    let all_non_bought: Vec<&parts_geom::PartInstance> = mesh
        .parts
        .iter()
        .filter(|p| !matches!(p.kind, PartKind::Bought { .. }))
        .collect();
    // For multi-process hybrid assemblies (e.g., `ServoBracket` or declarative assemblies combining
    // CNC 6061-T6 blocks + bent sheet metal + FR4 PCB + 3D-printed housings), evaluate CNC
    // machinability on the CNC-milled solid(s) rather than misclassifying bent sheet metal,
    // PCBs, or 3D-printed parts as milled blocks.
    let declared_cnc_names: HashSet<String> = if matches!(doc.model_kind, ModelKind::Declarative)
        && !doc.source.is_empty()
        && let Ok(prog) = parts_lang::ast::parse_program(&doc.source, false)
    {
        prog.parts
            .into_iter()
            .filter(|p| p.process.as_deref() == Some("cnc"))
            .map(|p| p.name)
            .collect()
    } else {
        HashSet::new()
    };
    let sheet_part_names: HashSet<&str> = doc
        .sheet_decls
        .iter()
        .map(|s| s.part_name.as_str())
        .collect();
    let explicit_cnc: Vec<&parts_geom::PartInstance> = all_non_bought
        .iter()
        .copied()
        .filter(|p| {
            let low = p.name.to_ascii_lowercase();
            let mat = p.material.to_ascii_lowercase();
            let is_sheet_or_pcb = sheet_part_names.contains(p.name.as_str())
                || mat.contains("sheet")
                || mat.contains("5052")
                || mat.contains("fr4")
                || mat.contains("fr-4")
                || mat.contains("pcb");
            if is_sheet_or_pcb {
                return false;
            }
            declared_cnc_names.contains(&p.name)
                || low.starts_with("cnc_")
                || low.contains("cnc")
                || mat.contains("6061")
                || mat.contains("7075")
                || mat.contains("alum")
                || mat.contains("steel")
                || mat.contains("titanium")
                || mat.contains("ti-6al")
                || mat.contains("brass")
                || mat.contains("copper")
        })
        .collect();
    let machined_parts: Vec<&parts_geom::PartInstance> =
        if matches!(doc.model_kind, ModelKind::ServoBracket) || !explicit_cnc.is_empty() {
            if explicit_cnc.is_empty() {
                all_non_bought
            } else {
                explicit_cnc
            }
        } else {
            all_non_bought
        };

    if machined_parts.is_empty() {
        let finding = CncFinding {
            kind: CncFindingKind::Undercut,
            severity: Severity::Fail,
            face: None,
            detail: "Scene contains zero machinable solid parts.".into(),
            measured: "0 machined parts".into(),
            limit: "≥ 1 machined solid".into(),
        };
        let check = CheckItem {
            code: DiagnosticCode::Solid,
            severity: Severity::Fail,
            title: "CNC machinable solid".into(),
            face: None,
            detail: finding.detail.clone(),
            measured: finding.measured.clone(),
            limit: finding.limit.clone(),
            evidence: EvidenceKind::Exact,
            calibration: cal_label,
        };
        return CncDfmReport {
            passed: false,
            mode: cfg.mode,
            recommended_setups: Vec::new(),
            accessible_face_pct: 0.0,
            undercut_faces: Vec::new(),
            min_internal_radius_mm: None,
            max_pocket_ld_ratio: 0.0,
            min_wall_mm: 0.0,
            iso286_results: Vec::new(),
            findings: vec![finding],
            checks: vec![check],
        };
    }

    let setups = allowed_setups(cfg.mode);
    let flip_setups: Vec<(String, Vec3)> = SETUP_FLIP
        .iter()
        .map(|s| (s.label.to_string(), s.dir))
        .collect();
    let indexed_setups: Vec<(String, Vec3)> = SETUP_3PLUS2
        .iter()
        .map(|s| (s.label.to_string(), s.dir))
        .collect();
    let five_axis_setups = five_axis_directions();

    let face_meta_map: HashMap<u32, &parts_geom::FaceMeta> =
        mesh.faces.iter().map(|f| (f.face_id, f)).collect();

    let mut findings: Vec<CncFinding> = Vec::new();
    let mut checks: Vec<CheckItem> = Vec::new();

    // Global accessibility accumulators
    let mut total_eval_area = 0.0f32;
    let mut accessible_eval_area = 0.0f32;
    let mut undercut_faces_set: BTreeSet<String> = BTreeSet::new();
    // Track per-face covering setup indices for greedy setup count minimization
    let mut face_covering_setups: Vec<(String, Vec<usize>)> = Vec::new();
    // Track undercut upgrade diagnostics per face
    let mut undercut_advice: BTreeMap<String, &'static str> = BTreeMap::new();

    // Global corner radius, pocket L/D, and thin wall accumulators
    let mut min_internal_radius: Option<f32> = None;
    let mut sharp_corner_faces: BTreeSet<String> = BTreeSet::new();
    let mut tight_fillet_faces: Vec<(String, f32)> = Vec::new();
    let mut max_pocket_ld = 0.0f32;
    let mut worst_pocket: Option<(String, f32, f32, f32, f32)> = None; // (face, depth, width, d_eff, ld)
    let mut min_wall_mm = f32::INFINITY;
    let mut thinnest_wall_face: Option<String> = None;

    for part in &machined_parts {
        let bvh = MeshBvh::from_part(mesh, part.part_id);
        if bvh.is_empty() {
            continue;
        }

        // 1. Thin wall measurement via BVH inward ray-cast
        if let Some((w, wface)) = measure_part_min_wall(mesh, part.part_id)
            && w < min_wall_mm
        {
            min_wall_mm = w;
            thinnest_wall_face = Some(wface);
        }

        // Collect triangles & per-face AABBs for this machined part
        let part_tris = collect_part_tris(mesh, part.part_id);
        let mut tris_by_face: HashMap<u32, Vec<usize>> = HashMap::new();
        let mut face_bounds: HashMap<u32, Aabb> = HashMap::new();
        for (ti, tri) in part_tris.iter().enumerate() {
            tris_by_face.entry(tri.face_id).or_default().push(ti);
            let b = face_bounds.entry(tri.face_id).or_insert(Aabb::EMPTY);
            b.include_point(tri.p0);
            b.include_point(tri.p1);
            b.include_point(tri.p2);
        }

        // 2. BVH ray-casting tool accessibility per face
        for (&fid, tri_indices) in &tris_by_face {
            let fmeta = face_meta_map.get(&fid).copied();
            let fpath = fmeta
                .map(|m| m.path.clone())
                .unwrap_or_else(|| format!("{}.face_{fid}", part.name));

            let face_area: f32 = tri_indices.iter().map(|&ti| part_tris[ti].area).sum();
            if face_area < 0.05 {
                continue;
            }

            // Skip raw stock vise-datum bottom face in 3-axis top setup (`z == part.bounds.min.z`, normal -Z)
            let is_bottom_stock_datum = {
                let fb = face_bounds[&fid];
                let avg_nz = tri_indices
                    .iter()
                    .map(|&ti| part_tris[ti].normal.z * part_tris[ti].area)
                    .sum::<f32>()
                    / face_area.max(1e-6);
                avg_nz < -0.95 && fb.max.z <= part.bounds.min.z + 0.25
            };
            if is_bottom_stock_datum && cfg.mode == CncMachineMode::ThreeAxisTop {
                continue;
            }

            total_eval_area += face_area;

            // Sample up to 12 largest triangles per face for fast, representative accessibility testing
            let mut sorted_tris = tri_indices.clone();
            sorted_tris.sort_by(|&a, &b| part_tris[b].area.total_cmp(&part_tris[a].area));
            let sample_tris = &sorted_tris[..sorted_tris.len().min(12)];

            // Evaluate accessibility across every allowed setup direction
            let mut covering_setups: Vec<usize> = Vec::new();
            let mut any_dir_accessible_area = 0.0f32;
            let mut sampled_total_area = 0.0f32;

            // Track per-triangle reachability so curved faces (like horizontal bores or fillets)
            // covered by the union of allowed setups (e.g. +Z top half and -Z bottom half) count cleanly!
            let mut tri_reached = vec![false; sample_tris.len()];
            for (si, &(_, sdir)) in setups.iter().enumerate() {
                let mut reached_count = 0usize;
                for (k, &ti) in sample_tris.iter().enumerate() {
                    if is_tri_accessible(&bvh, &part_tris[ti], sdir, r_tool) {
                        tri_reached[k] = true;
                        reached_count += 1;
                    }
                }
                if reached_count > 0 {
                    covering_setups.push(si);
                }
            }

            for (k, &ti) in sample_tris.iter().enumerate() {
                let a = part_tris[ti].area;
                sampled_total_area += a;
                if tri_reached[k] {
                    any_dir_accessible_area += a;
                }
            }

            let reach_ratio = if sampled_total_area > 1e-6 {
                any_dir_accessible_area / sampled_total_area
            } else {
                1.0
            };
            accessible_eval_area += face_area * reach_ratio;

            if reach_ratio >= 0.65 {
                if !covering_setups.is_empty() {
                    face_covering_setups.push((fpath, covering_setups));
                }
            } else {
                undercut_faces_set.insert(fpath.clone());

                // Classify what machine upgrade or tooling would unlock this face
                let reachable_in = |alt: &[(String, Vec3)]| -> bool {
                    let mut ok_a = 0.0f32;
                    for &ti in sample_tris {
                        if alt
                            .iter()
                            .any(|&(_, d)| is_tri_accessible(&bvh, &part_tris[ti], d, r_tool))
                        {
                            ok_a += part_tris[ti].area;
                        }
                    }
                    ok_a / sampled_total_area.max(1e-6) >= 0.65
                };

                let advice = if cfg.mode == CncMachineMode::ThreeAxisTop
                    && reachable_in(&flip_setups)
                {
                    "reachable with 2-setup vise flip (`ThreeAxisFlip`: +Z / -Z)"
                } else if matches!(
                    cfg.mode,
                    CncMachineMode::ThreeAxisTop | CncMachineMode::ThreeAxisFlip
                ) && reachable_in(&indexed_setups)
                {
                    "reachable with 3+2 indexed setup (`Indexed3Plus2`: ±X/±Y/±Z)"
                } else if cfg.mode != CncMachineMode::FiveAxisContinuous
                    && reachable_in(&five_axis_setups)
                {
                    "reachable with 5-axis continuous / tilted indexing (`FiveAxisContinuous`)"
                } else {
                    "true interior undercut unreachable from all 6 cardinal axes — requires T-slot/dovetail cutter, 5-axis reach, or redesign"
                };
                undercut_advice.insert(fpath, advice);
            }
        }

        // 3. Internal concave vertical corner & fillet radius analysis
        let corner_analysis = analyze_internal_vertical_corners(
            &bvh,
            &part_tris,
            &face_meta_map,
            &setups,
            cfg.mode,
            r_tool,
        );
        if let Some(r_min) = corner_analysis.min_radius_mm {
            min_internal_radius = Some(min_internal_radius.map_or(r_min, |prev| prev.min(r_min)));
        }
        for sf in corner_analysis.sharp_faces {
            sharp_corner_faces.insert(sf);
        }
        tight_fillet_faces.extend(corner_analysis.tight_fillets);

        // 4. Deep pocket L/D ratio analysis across allowed setup axes
        let pocket_axes: Vec<Vec3> = match cfg.mode {
            CncMachineMode::ThreeAxisTop => vec![Vec3::Z],
            CncMachineMode::ThreeAxisFlip => vec![Vec3::Z, Vec3::new(0.0, 0.0, -1.0)],
            CncMachineMode::Indexed3Plus2 | CncMachineMode::FiveAxisContinuous => vec![
                Vec3::Z,
                Vec3::new(0.0, 0.0, -1.0),
                Vec3::X,
                Vec3::new(-1.0, 0.0, 0.0),
                Vec3::Y,
                Vec3::new(0.0, -1.0, 0.0),
            ],
        };
        if let Some((pface, depth, width, d_eff, ld)) = analyze_deep_pockets(
            &bvh,
            &part_tris,
            &face_bounds,
            &face_meta_map,
            &pocket_axes,
            &lib,
            min_internal_radius,
            cfg.min_tool_diameter_mm,
        ) && ld > max_pocket_ld
        {
            max_pocket_ld = ld;
            worst_pocket = Some((pface, depth, width, d_eff, ld));
        }
    }

    let accessible_face_pct = if total_eval_area > 1e-6 {
        ((accessible_eval_area / total_eval_area) * 100.0).clamp(0.0, 100.0)
    } else {
        100.0
    };

    // Greedy setup cover to compute recommended_setups
    let recommended_setups = compute_recommended_setups(&setups, &face_covering_setups);
    let undercut_faces: Vec<String> = undercut_faces_set.into_iter().collect();

    // Emit accessibility / undercut findings & CheckItem
    if !undercut_faces.is_empty() {
        let first_face = undercut_faces[0].clone();
        let advice_summary = undercut_advice
            .get(&first_face)
            .copied()
            .unwrap_or("requires additional setup or specialty cutter");
        let detail = format!(
            "{} face(s) unreachable in {} ({accessible_face_pct:.1}% area accessible): {} — {advice_summary}.",
            undercut_faces.len(),
            cfg.mode.as_str(),
            undercut_faces
                .iter()
                .take(4)
                .cloned()
                .collect::<Vec<_>>()
                .join(", ")
        );
        findings.push(CncFinding {
            kind: CncFindingKind::Undercut,
            severity: Severity::Fail,
            face: Some(first_face.clone()),
            detail: detail.clone(),
            measured: format!(
                "{accessible_face_pct:.1}% accessible · {} undercut(s)",
                undercut_faces.len()
            ),
            limit: format!("100% reachable in {}", cfg.mode.as_str()),
        });
        checks.push(CheckItem {
            code: DiagnosticCode::Retain,
            severity: Severity::Fail,
            title: "CNC tool accessibility / undercuts".into(),
            face: Some(first_face),
            detail,
            measured: format!(
                "{accessible_face_pct:.1}% ({} blocked)",
                undercut_faces.len()
            ),
            limit: "0 undercuts".into(),
            evidence: EvidenceKind::Exact,
            calibration: cal_label.clone(),
        });
    } else {
        checks.push(CheckItem {
            code: DiagnosticCode::Retain,
            severity: Severity::Pass,
            title: "CNC tool accessibility".into(),
            face: None,
            detail: format!(
                "100.0% of machinable surface area is accessible in {} using {} setup(s) [{}].",
                cfg.mode.as_str(),
                recommended_setups.len().max(1),
                recommended_setups.join(", ")
            ),
            measured: format!(
                "{accessible_face_pct:.1}% · {} setup(s)",
                recommended_setups.len().max(1)
            ),
            limit: "0 undercuts".into(),
            evidence: EvidenceKind::Exact,
            calibration: cal_label.clone(),
        });
    }

    // Emit setup-count advisory when multiple setups are required
    if recommended_setups.len() >= 2 {
        let sev = if recommended_setups.len() >= 4 {
            Severity::Warn
        } else {
            Severity::Pass
        };
        findings.push(CncFinding {
            kind: CncFindingKind::SetupCount,
            severity: sev,
            face: None,
            detail: format!(
                "Machining requires {} distinct spindle setups [{}].",
                recommended_setups.len(),
                recommended_setups.join(", ")
            ),
            measured: format!("{} setups", recommended_setups.len()),
            limit: "Minimize fixture setups".into(),
        });
    }

    // Emit SharpInternalCorner findings & CheckItem
    if !sharp_corner_faces.is_empty() {
        let sharp_list: Vec<String> = sharp_corner_faces.into_iter().collect();
        let detail = format!(
            "Sharp internal vertical corner(s) (R = 0.00 mm < 0.50 mm minimum; rotating Ø{:.1} mm endmill requires R ≥ {:.2} mm) on: {}.",
            cfg.min_tool_diameter_mm,
            r_tool,
            sharp_list
                .iter()
                .take(4)
                .cloned()
                .collect::<Vec<_>>()
                .join(", ")
        );
        findings.push(CncFinding {
            kind: CncFindingKind::SharpInternalCorner,
            severity: Severity::Fail,
            face: sharp_list.first().cloned(),
            detail: detail.clone(),
            measured: "R = 0.00 mm (sharp)".into(),
            limit: format!("R ≥ {:.2} mm (min 0.50 mm)", r_tool.max(0.5)),
        });
        checks.push(CheckItem {
            code: DiagnosticCode::Retain,
            severity: Severity::Fail,
            title: "CNC internal corner radius".into(),
            face: sharp_list.first().cloned(),
            detail,
            measured: "R = 0.00 mm".into(),
            limit: format!("R ≥ {:.2} mm", r_tool.max(0.5)),
            evidence: EvidenceKind::Exact,
            calibration: cal_label.clone(),
        });
    } else if let Some((tface, tr)) = tight_fillet_faces
        .iter()
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .cloned()
    {
        let sev = if tr < 0.5 {
            Severity::Fail
        } else {
            Severity::Warn
        };
        let detail = format!(
            "Internal vertical fillet radius R = {tr:.2} mm on `{tface}` is smaller than configured min endmill radius {:.2} mm (Ø{:.1} mm).",
            r_tool, cfg.min_tool_diameter_mm
        );
        findings.push(CncFinding {
            kind: CncFindingKind::SharpInternalCorner,
            severity: sev,
            face: Some(tface.clone()),
            detail: detail.clone(),
            measured: format!("R = {tr:.2} mm"),
            limit: format!("R ≥ {:.2} mm", r_tool.max(0.5)),
        });
        checks.push(CheckItem {
            code: DiagnosticCode::Retain,
            severity: sev,
            title: "CNC internal corner radius".into(),
            face: Some(tface),
            detail,
            measured: format!("R = {tr:.2} mm"),
            limit: format!("R ≥ {:.2} mm", r_tool.max(0.5)),
            evidence: EvidenceKind::Exact,
            calibration: cal_label.clone(),
        });
    }

    // Emit DeepPocketAspect findings & CheckItem
    let fail_ld = cfg.max_pocket_ld_ratio.max(4.5);
    let warn_ld = 4.0f32.min(fail_ld * 0.75);
    if let Some((pface, depth, width, d_eff, ld)) = worst_pocket {
        let too_narrow_for_shop = width + 0.05 < cfg.min_tool_diameter_mm;
        let sev = if ld > fail_ld || too_narrow_for_shop {
            Severity::Fail
        } else if ld > warn_ld {
            Severity::Warn
        } else {
            Severity::Pass
        };
        let detail = if too_narrow_for_shop {
            format!(
                "Pocket `{pface}` width {width:.2} mm is narrower than configured min endmill Ø{:.1} mm (depth {depth:.1} mm, L/D = {ld:.2}).",
                cfg.min_tool_diameter_mm
            )
        } else if sev == Severity::Fail {
            format!(
                "Deep narrow pocket `{pface}` (depth {depth:.1} mm, width {width:.1} mm, max tool Ø{d_eff:.1} mm) has aspect ratio L/D = {ld:.2} > {fail_ld:.1} long-reach limit."
            )
        } else if sev == Severity::Warn {
            format!(
                "Pocket `{pface}` (depth {depth:.1} mm, width {width:.1} mm, tool Ø{d_eff:.1} mm) has aspect ratio L/D = {ld:.2} > {warn_ld:.1} — requires long-reach endmill (6×D) and reduced feed."
            )
        } else {
            format!(
                "Deepest pocket `{pface}` (depth {depth:.1} mm, width {width:.1} mm, tool Ø{d_eff:.1} mm) stays within L/D = {ld:.2} ≤ {warn_ld:.1} normal flute reach."
            )
        };
        if sev != Severity::Pass {
            findings.push(CncFinding {
                kind: CncFindingKind::DeepPocketAspect,
                severity: sev,
                face: Some(pface.clone()),
                detail: detail.clone(),
                measured: format!("L/D = {ld:.2} ({depth:.1}/{d_eff:.1} mm)"),
                limit: format!("L/D ≤ {warn_ld:.1} warn / ≤ {fail_ld:.1} fail"),
            });
        }
        checks.push(CheckItem {
            code: DiagnosticCode::Retain,
            severity: sev,
            title: "CNC pocket depth aspect ratio (L/D)".into(),
            face: Some(pface),
            detail,
            measured: format!("L/D = {ld:.2}"),
            limit: format!("≤ {fail_ld:.1} (long-reach)"),
            evidence: EvidenceKind::Exact,
            calibration: cal_label.clone(),
        });
    }

    // Emit ThinMetalWall finding & CheckItem
    let wall_limit = cfg.material.min_wall_mm();
    let eff_min_wall = if min_wall_mm.is_finite() {
        min_wall_mm
    } else {
        let s = mesh.bounds.size();
        s.x.min(s.y).min(s.z).max(0.0)
    };
    let wall_sev = if eff_min_wall < wall_limit {
        Severity::Fail
    } else if eff_min_wall < wall_limit * 1.25 {
        Severity::Warn
    } else {
        Severity::Pass
    };
    let wall_detail = if wall_sev == Severity::Fail {
        format!(
            "Minimum machined wall {eff_min_wall:.2} mm on {} is below {wall_limit:.2} mm rigidity floor for {} — chatter and deflection risk.",
            thinnest_wall_face.as_deref().unwrap_or("shell"),
            cfg.material.as_str()
        )
    } else {
        format!(
            "Minimum machined wall {eff_min_wall:.2} mm on {} satisfies ≥ {wall_limit:.2} mm requirement for {}.",
            thinnest_wall_face.as_deref().unwrap_or("shell"),
            cfg.material.as_str()
        )
    };
    if wall_sev != Severity::Pass {
        findings.push(CncFinding {
            kind: CncFindingKind::ThinMetalWall,
            severity: wall_sev,
            face: thinnest_wall_face.clone(),
            detail: wall_detail.clone(),
            measured: format!("{eff_min_wall:.2} mm"),
            limit: format!("≥ {wall_limit:.2} mm ({})", cfg.material.as_str()),
        });
    }
    checks.push(CheckItem {
        code: DiagnosticCode::Wall,
        severity: wall_sev,
        title: format!("CNC minimum wall ({})", cfg.material.as_str()),
        face: thinnest_wall_face,
        detail: wall_detail,
        measured: format!("{eff_min_wall:.2} mm"),
        limit: format!("≥ {wall_limit:.2} mm"),
        evidence: EvidenceKind::Exact,
        calibration: cal_label.clone(),
    });

    // Evaluate all declared ISO 286-1/2 fits
    let mut iso286_results: Vec<Iso286FitResult> = Vec::new();
    for (label, nominal_mm, spec_str) in &cfg.iso286_fits {
        match parse_iso286_fit(spec_str).and_then(|s| evaluate_iso286_fit(*nominal_mm, &s)) {
            Ok(fit_res) => {
                // If the scene has a cylindrical face matching `label`, check drawn bore diameter against hole limits
                let mut face_violation: Option<String> = None;
                if let Some(fmeta) = mesh.face_by_path(label)
                    && let SurfaceKind::Cylinder { radius, .. } = fmeta.kind
                {
                    let drawn_d = f64::from(2.0 * radius);
                    if drawn_d < fit_res.hole.min_mm - 0.005
                        || drawn_d > fit_res.hole.max_mm + 0.005
                    {
                        face_violation = Some(format!(
                            "Drawn bore `{label}` Ø{drawn_d:.4} mm lies outside ISO 286 {} [{:.4}, {:.4} mm].",
                            fit_res.spec.hole, fit_res.hole.min_mm, fit_res.hole.max_mm
                        ));
                    }
                }

                if let Some(msg) = face_violation {
                    findings.push(CncFinding {
                        kind: CncFindingKind::Iso286FitViolation,
                        severity: Severity::Fail,
                        face: Some(label.clone()),
                        detail: msg.clone(),
                        measured: format!("Ø{nominal_mm:.3} {spec_str} mismatch"),
                        limit: format!(
                            "[{:.4}, {:.4} mm]",
                            fit_res.hole.min_mm, fit_res.hole.max_mm
                        ),
                    });
                    checks.push(CheckItem {
                        code: DiagnosticCode::Fit,
                        severity: Severity::Fail,
                        title: format!("ISO 286 fit `{label}` ({spec_str})"),
                        face: Some(label.clone()),
                        detail: msg,
                        measured: "bore out of ISO 286 zone".into(),
                        limit: format!(
                            "[{:.4}, {:.4} mm]",
                            fit_res.hole.min_mm, fit_res.hole.max_mm
                        ),
                        evidence: EvidenceKind::Exact,
                        calibration: "ISO 286-1/2".into(),
                    });
                } else {
                    checks.push(CheckItem {
                        code: DiagnosticCode::Fit,
                        severity: Severity::Pass,
                        title: format!("ISO 286 fit `{label}` ({spec_str})"),
                        face: Some(label.clone()),
                        detail: fit_res.summary.clone(),
                        measured: format!(
                            "[{:+.1}, {:+.1} µm] ({})",
                            fit_res.min_clearance_um, fit_res.max_clearance_um, fit_res.fit_class
                        ),
                        limit: format!("Ø{nominal_mm:.2} {}", fit_res.spec),
                        evidence: EvidenceKind::Exact,
                        calibration: "ISO 286-1/2".into(),
                    });
                }
                iso286_results.push(fit_res);
            }
            Err(err) => {
                findings.push(CncFinding {
                    kind: CncFindingKind::Iso286FitViolation,
                    severity: Severity::Fail,
                    face: Some(label.clone()),
                    detail: err.clone(),
                    measured: spec_str.clone(),
                    limit: "Valid ISO 286-1/2 fit".into(),
                });
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: Severity::Fail,
                    title: format!("ISO 286 fit `{label}`"),
                    face: Some(label.clone()),
                    detail: err,
                    measured: spec_str.clone(),
                    limit: "Valid ISO 286-1/2 fit".into(),
                    evidence: EvidenceKind::Exact,
                    calibration: "ISO 286-1/2".into(),
                });
            }
        }
    }

    let passed = !findings.iter().any(|f| f.severity == Severity::Fail)
        && !checks.iter().any(|c| c.severity == Severity::Fail);

    CncDfmReport {
        passed,
        mode: cfg.mode,
        recommended_setups,
        accessible_face_pct,
        undercut_faces,
        min_internal_radius_mm: min_internal_radius,
        max_pocket_ld_ratio: max_pocket_ld,
        min_wall_mm: eff_min_wall,
        iso286_results,
        findings,
        checks,
    }
}

// ============================================================================
// Internal Ray-Casting Accessibility, Corner & Pocket Geometry Helpers
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct PartTri {
    p0: Vec3,
    p1: Vec3,
    p2: Vec3,
    normal: Vec3,
    centroid: Vec3,
    area: f32,
    face_id: u32,
}

fn collect_part_tris(mesh: &SceneMesh, part_id: u32) -> Vec<PartTri> {
    let mut out = Vec::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if v0.part_id != part_id {
            continue;
        }
        let p0 = Vec3::from_array(v0.pos);
        let p1 = Vec3::from_array(mesh.vertices[tri[1] as usize].pos);
        let p2 = Vec3::from_array(mesh.vertices[tri[2] as usize].pos);
        let cross = p1.sub(p0).cross(p2.sub(p0));
        let len = cross.len();
        if len < 1e-7 {
            continue;
        }
        out.push(PartTri {
            p0,
            p1,
            p2,
            normal: cross.scale(1.0 / len),
            centroid: p0.add(p1).add(p2).scale(1.0 / 3.0),
            area: 0.5 * len,
            face_id: v0.face_id,
        });
    }
    out
}

fn ortho_basis(dir: Vec3) -> (Vec3, Vec3) {
    let up = if dir.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
    let u = dir.cross(up).normalize();
    let v = dir.cross(u).normalize();
    (u, v)
}

/// Test whether a triangle centroid is accessible along spindle setup direction `d`
/// using center + 4 perimeter rays at tool radius `r_tool`.
fn is_tri_accessible(bvh: &MeshBvh, tri: &PartTri, d: Vec3, r_tool: f32) -> bool {
    const EPS: f32 = 0.05;
    let nd = tri.normal.dot(d);
    if nd <= -0.05 {
        return false;
    }

    // 1. Direct line-of-sight ray from surface point `p + n * eps` along `+d`
    let p_surf = tri.centroid.add(tri.normal.scale(EPS));
    if bvh.ray_cast(p_surf, d, EPS, 1000.0).is_some() {
        return false;
    }

    // 2. Endmill body clearance (center + 4 perimeter rays around tool centerline)
    let (u, v) = ortho_basis(d);
    let r_perim = (r_tool * 0.80).max(0.2);

    let tool_center_clear = |center: Vec3| -> bool {
        if bvh.ray_cast(center, d, EPS, 1000.0).is_some() {
            return false;
        }
        let offsets = [
            u.scale(r_perim),
            u.scale(-r_perim),
            v.scale(r_perim),
            v.scale(-r_perim),
        ];
        for off in offsets {
            let ro = center.add(off);
            if bvh.ray_cast(ro, d, EPS, 1000.0).is_some() {
                return false;
            }
        }
        true
    };

    let n_perp = tri.normal.sub(d.scale(nd));
    let n_perp_len = n_perp.len();
    if nd < 0.35 && n_perp_len > 1e-3 {
        // Side / steep wall: endmill flank touches `p` from the outward normal side `+u_out`
        let u_out = n_perp.scale(1.0 / n_perp_len);
        let c_tool = tri
            .centroid
            .add(u_out.scale(r_tool + EPS))
            .add(d.scale(EPS));
        // Ensure tool center itself is outside the solid (not buried inside a narrow < 2*r_tool slot!)
        if bvh.point_inside(c_tool) {
            return false;
        }
        tool_center_clear(c_tool)
    } else {
        // Horizontal or sloped floor: endmill face can touch `p` centered at `p` OR offset by up to
        // `r_tool` tangentially in any of 8 directions (including 45° diagonals into rounded corners).
        if tool_center_clear(p_surf) {
            return true;
        }
        let d_pp = u.add(v).normalize();
        let d_pm = u.sub(v).normalize();
        let unit_dirs = [
            u,
            u.scale(-1.0),
            v,
            v.scale(-1.0),
            d_pp,
            d_pp.scale(-1.0),
            d_pm,
            d_pm.scale(-1.0),
        ];
        for scale in [r_tool, r_tool * 0.6] {
            if unit_dirs.iter().any(|&dir_v| {
                let cand = p_surf.add(dir_v.scale(scale));
                !bvh.point_inside(cand) && tool_center_clear(cand)
            }) {
                return true;
            }
        }
        false
    }
}

fn compute_recommended_setups(
    setups: &[(String, Vec3)],
    face_covering: &[(String, Vec<usize>)],
) -> Vec<String> {
    if setups.is_empty() {
        return Vec::new();
    }
    if face_covering.is_empty() {
        return vec![setups[0].0.clone()];
    }

    let mut uncovered: HashSet<usize> = (0..face_covering.len()).collect();
    let mut chosen: Vec<usize> = Vec::new();

    // Always prefer +Z (index 0) first if it covers any faces
    if face_covering.iter().any(|(_, s)| s.contains(&0)) {
        chosen.push(0);
        uncovered.retain(|&fi| !face_covering[fi].1.contains(&0));
    }

    while !uncovered.is_empty() {
        let mut best_setup: Option<(usize, usize)> = None;
        for si in 0..setups.len() {
            if chosen.contains(&si) {
                continue;
            }
            let gain = uncovered
                .iter()
                .filter(|&&fi| face_covering[fi].1.contains(&si))
                .count();
            if gain > 0 && best_setup.is_none_or(|(_, bg)| gain > bg) {
                best_setup = Some((si, gain));
            }
        }
        let Some((si, _)) = best_setup else {
            break;
        };
        chosen.push(si);
        uncovered.retain(|&fi| !face_covering[fi].1.contains(&si));
    }

    chosen.into_iter().map(|si| setups[si].0.clone()).collect()
}

struct CornerAnalysis {
    min_radius_mm: Option<f32>,
    sharp_faces: Vec<String>,
    tight_fillets: Vec<(String, f32)>,
}

fn analyze_internal_vertical_corners(
    bvh: &MeshBvh,
    tris: &[PartTri],
    face_meta: &HashMap<u32, &parts_geom::FaceMeta>,
    setups: &[(String, Vec3)],
    mode: CncMachineMode,
    r_tool: f32,
) -> CornerAnalysis {
    const QUANT: f64 = 500.0; // 0.002 mm quantization for robust shared-edge stitching
    type VKey = (i64, i64, i64);

    let q = |p: Vec3| -> VKey {
        (
            (f64::from(p.x) * QUANT).round() as i64,
            (f64::from(p.y) * QUANT).round() as i64,
            (f64::from(p.z) * QUANT).round() as i64,
        )
    };

    // Setup axes along which vertical pocket walls run
    let setup_axes: Vec<Vec3> = match mode {
        CncMachineMode::ThreeAxisTop | CncMachineMode::ThreeAxisFlip => vec![Vec3::Z],
        CncMachineMode::Indexed3Plus2 | CncMachineMode::FiveAxisContinuous => {
            vec![Vec3::Z, Vec3::X, Vec3::Y]
        }
    };

    // Map undirected edge -> adjacent triangles
    type EdgeAdjMap = HashMap<(VKey, VKey), Vec<(usize, Vec3, Vec3)>>;
    let mut edge_adj: EdgeAdjMap = HashMap::new();
    for (ti, tri) in tris.iter().enumerate() {
        let verts = [tri.p0, tri.p1, tri.p2];
        for e in 0..3 {
            let a = verts[e];
            let b = verts[(e + 1) % 3];
            let ka = q(a);
            let kb = q(b);
            if ka == kb {
                continue;
            }
            let key = if ka < kb { (ka, kb) } else { (kb, ka) };
            edge_adj.entry(key).or_default().push((ti, a, b));
        }
    }

    let mut min_radius: Option<f32> = None;
    let mut sharp_faces: BTreeSet<String> = BTreeSet::new();
    let mut tight_fillets: Vec<(String, f32)> = Vec::new();

    // 1. Check analytic concave cylindrical corner fillets (exclude full 360° drilled bores)
    let mut cyl_normals_by_face: HashMap<u32, Vec<Vec3>> = HashMap::new();
    let mut cyl_centroids_by_face: HashMap<u32, Vec<Vec3>> = HashMap::new();
    for tri in tris {
        if let Some(meta) = face_meta.get(&tri.face_id)
            && matches!(meta.kind, SurfaceKind::Cylinder { .. })
        {
            cyl_normals_by_face
                .entry(tri.face_id)
                .or_default()
                .push(tri.normal);
            cyl_centroids_by_face
                .entry(tri.face_id)
                .or_default()
                .push(tri.centroid);
        }
    }

    for (&fid, normals) in &cyl_normals_by_face {
        let Some(meta) = face_meta.get(&fid) else {
            continue;
        };
        let SurfaceKind::Cylinder { radius, axis } = meta.kind else {
            continue;
        };
        let axis_n = axis.normalize();
        if !setup_axes.iter().any(|&sa| axis_n.dot(sa).abs() > 0.85) {
            continue;
        }
        let Some(cents) = cyl_centroids_by_face.get(&fid) else {
            continue;
        };
        if cents.len() < 2 {
            continue;
        }

        // Determine concavity: on an internal cylinder, triangle normals point toward the cylinder center
        // Check average dot(n_i, centroid_avg - c_i) > 0
        let avg_c = cents
            .iter()
            .fold(Vec3::ZERO, |acc, &c| acc.add(c))
            .scale(1.0 / cents.len() as f32);
        let inward_score: f32 = cents
            .iter()
            .zip(normals.iter())
            .map(|(&c, &n)| {
                let to_center = avg_c.sub(c);
                let radial = to_center.sub(axis_n.scale(to_center.dot(axis_n)));
                n.dot(radial)
            })
            .sum();
        if inward_score <= 0.0 {
            continue; // External convex fillet/boss
        }

        // Compute angular sweep around cylinder axis to distinguish partial-arc pocket fillets (< 300°)
        // from full 360° drilled holes (which are drilled rather than endmill-pocketed).
        let (u, v) = ortho_basis(axis_n);
        let mut angles: Vec<f32> = normals
            .iter()
            .map(|&n| n.dot(v).atan2(n.dot(u)).rem_euclid(2.0 * PI))
            .collect();
        angles.sort_by(|a, b| a.total_cmp(b));
        let mut max_gap = 0.0f32;
        for i in 0..angles.len() {
            let next = if i + 1 < angles.len() {
                angles[i + 1]
            } else {
                angles[0] + 2.0 * PI
            };
            max_gap = max_gap.max(next - angles[i]);
        }
        let sweep_deg = (2.0 * PI - max_gap).to_degrees();
        if sweep_deg < 300.0 {
            min_radius = Some(min_radius.map_or(radius, |p| p.min(radius)));
            if radius < 0.5 || radius + 0.02 < r_tool {
                tight_fillets.push((meta.path.clone(), radius));
            }
        }
    }

    // 2. Scan shared edges for sharp internal concave vertical corners (dihedral < 165°)
    for adj in edge_adj.values() {
        if adj.len() != 2 {
            continue;
        }
        let (ti_a, p_a, p_b) = adj[0];
        let (ti_b, _, _) = adj[1];
        let ta = &tris[ti_a];
        let tb = &tris[ti_b];

        let edge_vec = p_b.sub(p_a);
        let edge_len = edge_vec.len();
        if edge_len < 0.5 {
            continue;
        }
        let e_dir = edge_vec.scale(1.0 / edge_len);

        // Require vertical/tool-axis aligned wall edge (endmills cut flat floors at 90° cleanly!)
        let aligned_with_setup = setup_axes.iter().any(|&sa| e_dir.dot(sa).abs() > 0.70);
        if !aligned_with_setup {
            continue;
        }

        // Skip internal smooth facets belonging to analytic cylindrical fillets (even if boolean
        // splitting assigned separate `face_id`s to sub-patches of the same fillet arc!).
        let cyl_r_a = face_meta.get(&ta.face_id).and_then(|m| match m.kind {
            SurfaceKind::Cylinder { radius, .. } => Some(radius),
            _ => None,
        });
        let cyl_r_b = face_meta.get(&tb.face_id).and_then(|m| match m.kind {
            SurfaceKind::Cylinder { radius, .. } => Some(radius),
            _ => None,
        });
        if let (Some(ra), Some(rb)) = (cyl_r_a, cyl_r_b)
            && (ra - rb).abs() < 0.05
            && ra >= 0.45
        {
            min_radius = Some(min_radius.map_or(ra, |p| p.min(ra)));
            continue;
        }

        // Dihedral angle check: interior dihedral < 165° means bend between normals > 15°
        let dot_n = ta.normal.dot(tb.normal).clamp(-1.0, 1.0);
        let bend_rad = dot_n.acos();
        let bend_deg = bend_rad.to_degrees();
        let dihedral_deg = 180.0 - bend_deg;
        if dihedral_deg >= 165.0 {
            continue;
        }

        // Concavity test: inward bend toward opposing triangle centroid
        let mid = p_a.add(p_b).scale(0.5);
        let to_b = tb.centroid.sub(mid);
        let to_a = ta.centroid.sub(mid);
        let concave = ta.normal.dot(to_b) > 1e-3 && tb.normal.dot(to_a) > 1e-3;
        if !concave {
            continue;
        }

        // Endmills natively cut sharp 90° floor-to-wall corners: if ANY allowed spindle direction
        // `sdir` is perpendicular to the edge (`e_dir · sdir ≈ 0`), faces directly onto one of the
        // two surfaces (floor: `n · sdir > 0.85`), runs parallel to the other (wall: `|n · sdir| < 0.25`),
        // AND can actually reach both triangles, this edge is a flat floor-to-wall junction, not a
        // vertical internal corner requiring an endmill radius!
        let is_cuttable_floor_wall = setups.iter().any(|&(_, sdir)| {
            if e_dir.dot(sdir).abs() > 0.25 {
                return false;
            }
            let a_floor_b_wall = ta.normal.dot(sdir) > 0.85 && tb.normal.dot(sdir).abs() < 0.25;
            let b_floor_a_wall = tb.normal.dot(sdir) > 0.85 && ta.normal.dot(sdir).abs() < 0.25;
            (a_floor_b_wall || b_floor_a_wall)
                && is_tri_accessible(bvh, ta, sdir, r_tool)
                && is_tri_accessible(bvh, tb, sdir, r_tool)
        });
        if is_cuttable_floor_wall {
            continue;
        }

        let fname = face_meta
            .get(&ta.face_id)
            .map(|m| m.path.clone())
            .unwrap_or_else(|| format!("face_{}", ta.face_id));

        // Distinguish tessellated planar fillet arcs (`15° < bend < 45°` with short arc chord width)
        // from genuine sharp internal vertical corners (`bend >= 45°`, e.g., 90° rectangular pockets).
        if bend_deg < 45.0 {
            let chord_a = coplanar_strip_perp_width(tris, ta, p_a, e_dir);
            let chord_b = coplanar_strip_perp_width(tris, tb, p_a, e_dir);
            // Pick the unclipped arc chord: if one side is a long straight wall (> 5 mm) and the
            // other is an arc facet, pick the arc facet; if both are arc facets, pick the larger.
            let chord = match (chord_a <= 5.0, chord_b <= 5.0) {
                (true, true) => chord_a.max(chord_b),
                (true, false) => chord_a,
                (false, true) => chord_b,
                (false, false) => chord_a.min(chord_b),
            };
            let half_sin = (bend_rad * 0.5).sin();
            if chord > 0.05 && half_sin > 1e-4 {
                let r_est = chord / (2.0 * half_sin);
                if (0.45..=25.0).contains(&r_est) && chord <= r_est * 1.5 {
                    min_radius = Some(min_radius.map_or(r_est, |p| p.min(r_est)));
                    if r_est < 0.5 || r_est + 0.05 < r_tool {
                        tight_fillets.push((fname, r_est));
                    }
                    continue;
                }
            }
        }

        // Sharp internal vertical corner (`R = 0.0 mm`)
        min_radius = Some(0.0);
        sharp_faces.insert(fname);
    }

    CornerAnalysis {
        min_radius_mm: min_radius,
        sharp_faces: sharp_faces.into_iter().collect(),
        tight_fillets,
    }
}

/// Measure the full unsplit perpendicular width of the coplanar planar strip containing `seed`
/// orthogonal to `edge_dir`, recovering exact fillet chord widths even when CSG splits a strip
/// into multiple sub-triangles or `#k` sub-faces.
fn coplanar_strip_perp_width(
    tris: &[PartTri],
    seed: &PartTri,
    edge_origin: Vec3,
    edge_dir: Vec3,
) -> f32 {
    let n = seed.normal;
    let plane_d = n.dot(edge_origin);
    // Tangent direction in the facet plane orthogonal to the vertical edge
    let tang = edge_dir.cross(n).normalize();
    let seed_t = seed.centroid.sub(edge_origin).dot(tang);
    let sign = if seed_t >= 0.0 { 1.0 } else { -1.0 };

    let mut max_span = tri_perp_width_from_edge(seed, edge_origin, edge_dir);
    let mut min_t = 0.0f32;
    let mut max_t = 0.0f32;
    for p in [seed.p0, seed.p1, seed.p2] {
        let t = p.sub(edge_origin).dot(tang) * sign;
        min_t = min_t.min(t);
        max_t = max_t.max(t);
    }

    // Collect local coplanar triangles (within 8 mm of edge_origin along tang, same plane & normal)
    for tri in tris {
        if tri.normal.dot(n) < 0.998 {
            continue;
        }
        if (tri.centroid.dot(n) - plane_d).abs() > 0.025 {
            continue;
        }
        let mut lo = f32::INFINITY;
        let mut hi = f32::NEG_INFINITY;
        for p in [tri.p0, tri.p1, tri.p2] {
            let t = p.sub(edge_origin).dot(tang) * sign;
            lo = lo.min(t);
            hi = hi.max(t);
        }
        // Must overlap the strip on the same side of the edge (not a distant parallel wall!)
        if hi >= -0.02 && lo <= 6.0 && (lo <= max_t + 0.05 || hi >= min_t - 0.05) {
            min_t = min_t.min(lo);
            max_t = max_t.max(hi);
        }
    }
    max_span = max_span.max((max_t - min_t).max(0.0));
    max_span
}

/// Perpendicular width of triangle `tri` measured away from the line `(edge_origin, edge_dir)`.
fn tri_perp_width_from_edge(tri: &PartTri, edge_origin: Vec3, edge_dir: Vec3) -> f32 {
    let mut max_d = 0.0f32;
    for p in [tri.p0, tri.p1, tri.p2] {
        let rel = p.sub(edge_origin);
        let perp = rel.sub(edge_dir.scale(rel.dot(edge_dir)));
        let d = perp.len();
        if d > max_d {
            max_d = d;
        }
    }
    max_d
}

/// Detect enclosed recessed pockets along each allowed machining axis and compute worst `L / D`.
#[allow(clippy::too_many_arguments)]
fn analyze_deep_pockets(
    bvh: &MeshBvh,
    tris: &[PartTri],
    face_bounds: &HashMap<u32, Aabb>,
    face_meta: &HashMap<u32, &parts_geom::FaceMeta>,
    axes: &[Vec3],
    lib: &EndmillLibrary,
    min_internal_radius_mm: Option<f32>,
    min_tool_diameter_mm: f32,
) -> Option<(String, f32, f32, f32, f32)> {
    struct FloorProbe {
        probe: Vec3,
        floor_h: f32,
        rim_h: f32,
        min_span: f32,
        face_name: String,
    }

    let part_bounds = bvh.bounds();
    let mut worst: Option<(String, f32, f32, f32, f32)> = None;

    for &axis in axes {
        let (u, v) = ortho_basis(axis);
        // 4 opposing horizontal ray pairs (0°/180°, 45°/225°, 90°/270°, 135°/315°)
        let ray_pairs = [
            (u, u.scale(-1.0)),
            (u.add(v).normalize(), u.add(v).normalize().scale(-1.0)),
            (v, v.scale(-1.0)),
            (u.sub(v).normalize(), v.sub(u).normalize()),
        ];

        let max_proj = max_aabb_proj(&part_bounds, axis);

        // Group candidate recessed floor triangles by face_id (sample largest 4 per face)
        let mut floor_tris_by_face: HashMap<u32, Vec<usize>> = HashMap::new();
        for (ti, tri) in tris.iter().enumerate() {
            if tri.area < 0.25 {
                continue;
            }
            if tri.normal.dot(axis) < 0.85 {
                continue;
            }
            let floor_h = tri.centroid.dot(axis);
            if max_proj - floor_h < 1.0 {
                continue; // Outer top surface, not recessed
            }
            floor_tris_by_face.entry(tri.face_id).or_default().push(ti);
        }

        let mut probes: Vec<FloorProbe> = Vec::new();
        for (fid, mut list) in floor_tris_by_face {
            list.sort_by(|&a, &b| tris[b].area.total_cmp(&tris[a].area));
            let fname = face_meta
                .get(&fid)
                .map(|m| m.path.clone())
                .unwrap_or_else(|| format!("face_{fid}"));

            for &ti in list.iter().take(4) {
                let tri = &tris[ti];
                let floor_h = tri.centroid.dot(axis);
                // Probe slightly above the floor inside the cavity
                let probe = tri.centroid.add(axis.scale(0.30));
                if bvh.point_inside(probe) {
                    continue;
                }
                // Floor must be open along `axis` (not a blind roof/cavity ceiling)
                if bvh.ray_cast(probe, axis, 0.05, 1000.0).is_some() {
                    continue;
                }

                let mut min_span = f32::INFINITY;
                let mut rim_h = floor_h;
                let mut enclosed_pairs = 0usize;

                for (d_pos, d_neg) in ray_pairs {
                    if let (Some(hp), Some(hn)) = (
                        bvh.ray_cast(probe, d_pos, 0.05, 500.0),
                        bvh.ray_cast(probe, d_neg, 0.05, 500.0),
                    ) && hp.normal.dot(d_pos) < -0.15
                        && hn.normal.dot(d_neg) < -0.15
                    {
                        let span = hp.t + hn.t;
                        if span > 0.2 {
                            enclosed_pairs += 1;
                            if span < min_span {
                                min_span = span;
                            }
                            if let Some(bp) = face_bounds.get(&hp.face_id) {
                                rim_h = rim_h.max(max_aabb_proj(bp, axis));
                            }
                            if let Some(bn) = face_bounds.get(&hn.face_id) {
                                rim_h = rim_h.max(max_aabb_proj(bn, axis));
                            }
                        }
                    }
                }

                if enclosed_pairs == 0 || !min_span.is_finite() {
                    continue;
                }

                let depth = (rim_h - floor_h).max(0.0);
                if depth < 0.5 {
                    continue;
                }

                probes.push(FloorProbe {
                    probe,
                    floor_h,
                    rim_h,
                    min_span,
                    face_name: fname.clone(),
                });
            }
        }

        // Cluster coplanar floor probes that share unobstructed line-of-sight into distinct pockets;
        // inside each pocket, the inscribed pocket width is `max(min_span)` (filtering corner slivers!).
        let mut visited = vec![false; probes.len()];
        for i in 0..probes.len() {
            if visited[i] {
                continue;
            }
            visited[i] = true;
            let mut cluster = vec![i];
            let mut head = 0usize;
            while head < cluster.len() {
                let ci = cluster[head];
                head += 1;
                for j in 0..probes.len() {
                    if visited[j] {
                        continue;
                    }
                    if (probes[ci].floor_h - probes[j].floor_h).abs() > 0.35 {
                        continue;
                    }
                    let delta = probes[j].probe.sub(probes[ci].probe);
                    let dist = delta.len();
                    if dist < 0.05 {
                        visited[j] = true;
                        cluster.push(j);
                        continue;
                    }
                    let dir = delta.scale(1.0 / dist);
                    if bvh
                        .ray_cast(probes[ci].probe, dir, 0.05, dist - 0.05)
                        .is_none()
                    {
                        visited[j] = true;
                        cluster.push(j);
                    }
                }
            }

            // Pick the widest interior clearance probe in this connected pocket cavity
            let best_idx = *cluster
                .iter()
                .max_by(|&&a, &&b| probes[a].min_span.total_cmp(&probes[b].min_span))
                .unwrap();
            let pocket_width = probes[best_idx].min_span;
            let pocket_rim = cluster
                .iter()
                .map(|&idx| probes[idx].rim_h)
                .fold(probes[best_idx].floor_h, f32::max);
            let depth = (pocket_rim - probes[best_idx].floor_h).max(0.0);

            // Effective maximum endmill diameter that fits inside this pocket
            let corner_cap = match min_internal_radius_mm {
                Some(r) if r >= 0.5 => (2.0 * r).min(pocket_width),
                _ => pocket_width,
            };
            let d_eff = lib
                .largest_flat_fitting(corner_cap)
                .map(|t| t.diameter_mm)
                .unwrap_or_else(|| corner_cap.min(min_tool_diameter_mm).max(0.5));
            let ld = depth / d_eff.max(0.5);

            if worst.as_ref().is_none_or(|w| ld > w.4) {
                worst = Some((
                    probes[best_idx].face_name.clone(),
                    depth,
                    pocket_width,
                    d_eff,
                    ld,
                ));
            }
        }
    }

    worst
}

fn max_aabb_proj(b: &Aabb, axis: Vec3) -> f32 {
    let x = if axis.x >= 0.0 { b.max.x } else { b.min.x };
    let y = if axis.y >= 0.0 { b.max.y } else { b.min.y };
    let z = if axis.z >= 0.0 { b.max.z } else { b.min.z };
    x * axis.x + y * axis.y + z * axis.z
}
