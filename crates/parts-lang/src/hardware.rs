#![forbid(unsafe_code)]

use parts_geom::{BRepSolid, PartKind, Vec3, ops};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use toml_edit::{DocumentMut, Item};

const DENSITY_STEEL: f32 = 7.85;
const DENSITY_BRASS: f32 = 8.47;
const DENSITY_NDFEB: f32 = 7.50;

/// Schema identifier for Open Hardware Pack v1 TOML files.
pub const HARDWARE_PACK_SCHEMA: &str = "parts.hardware/v1";

/// Physical dimensional tolerance interval `[min, max]` around a `nominal` value (mm).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ToleranceBand {
    pub nominal: f32,
    pub min: f32,
    pub max: f32,
}

impl ToleranceBand {
    pub const fn new(nominal: f32, min: f32, max: f32) -> Self {
        Self { nominal, min, max }
    }

    pub const fn exact(nominal: f32) -> Self {
        Self {
            nominal,
            min: nominal,
            max: nominal,
        }
    }

    pub fn symmetric(nominal: f32, half_tol: f32) -> Self {
        let t = half_tol.abs();
        Self {
            nominal,
            min: nominal - t,
            max: nominal + t,
        }
    }

    pub fn width(&self) -> f32 {
        (self.max - self.min).max(0.0)
    }

    pub fn contains(&self, value: f32) -> bool {
        value >= self.min && value <= self.max
    }
}

/// FDM bore mating guidance from `[mating.fdm_bore]` in a `parts.hardware/v1` pack entry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FdmBoreMating {
    pub fit_class: String,
    pub recommended_bore_mm: ToleranceBand,
    pub min_depth_mm: f32,
    pub lead_in_chamfer_mm: f32,
    pub min_surrounding_wall_mm: f32,
    pub tool_access_mm: f32,
}

/// Parsed Open Hardware Pack (`parts.hardware/v1`) entry with full manufacturer tolerances
/// and FDM mating recommendations.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HardwarePackEntry {
    pub schema: String,
    pub sku: String,
    pub label: String,
    pub category: String,
    pub material: String,
    pub density_g_cm3: f32,
    pub unit_cost_eur: f32,
    pub color: [f32; 3],
    pub od_mm: ToleranceBand,
    pub id_mm: ToleranceBand,
    pub length_mm: ToleranceBand,
    pub head_d_mm: ToleranceBand,
    pub head_h_mm: ToleranceBand,
    pub fdm_bore: FdmBoreMating,
    pub source_path: Option<PathBuf>,
}

/// Engineering specification for an off-the-shelf hardware SKU in the Open Hardware Pack.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HardwareSpec {
    pub sku: &'static str,
    pub label: &'static str,
    pub material: &'static str,
    pub od_mm: f32,
    pub id_mm: f32,
    pub length_mm: f32,
    pub pilot_d_mm: f32,
    pub clearance_d_mm: f32,
    pub head_d_mm: f32,
    pub head_h_mm: f32,
    pub unit_cost_eur: f32,
    pub color: [f32; 3],
    pub density_g_cm3: f32,
}

#[derive(Debug, Clone, Copy)]
struct BuiltinToleranceMeta {
    sku: &'static str,
    category: &'static str,
    fit_class: &'static str,
    od: ToleranceBand,
    id: ToleranceBand,
    length: ToleranceBand,
    head_d: ToleranceBand,
    head_h: ToleranceBand,
    recommended_bore: ToleranceBand,
    min_depth_mm: f32,
    lead_in_chamfer_mm: f32,
    min_surrounding_wall_mm: f32,
    tool_access_mm: f32,
}

const CATALOG: &[HardwareSpec] = &[
    HardwareSpec {
        sku: "skf/608-2rs",
        label: "SKF 608-2RS Deep Groove Ball Bearing",
        material: "100Cr6 Bearing Steel",
        od_mm: 22.0,
        id_mm: 8.0,
        length_mm: 7.0,
        pilot_d_mm: 22.20,
        clearance_d_mm: 22.30,
        head_d_mm: 22.0,
        head_h_mm: 7.0,
        unit_cost_eur: 2.40,
        color: [0.68, 0.72, 0.77],
        density_g_cm3: DENSITY_STEEL,
    },
    HardwareSpec {
        sku: "skf/623-2rs",
        label: "SKF 623-2RS Deep Groove Ball Bearing",
        material: "100Cr6 Bearing Steel",
        od_mm: 10.0,
        id_mm: 3.0,
        length_mm: 4.0,
        pilot_d_mm: 10.20,
        clearance_d_mm: 10.30,
        head_d_mm: 10.0,
        head_h_mm: 4.0,
        unit_cost_eur: 1.80,
        color: [0.68, 0.72, 0.77],
        density_g_cm3: DENSITY_STEEL,
    },
    HardwareSpec {
        sku: "ruthex/rx-m2x4",
        label: "Ruthex M2×4.0 Heat-Set Insert",
        material: "CW614N Brass",
        od_mm: 3.6,
        id_mm: 2.0,
        length_mm: 4.0,
        pilot_d_mm: 3.34,
        clearance_d_mm: 2.3,
        head_d_mm: 3.6,
        head_h_mm: 4.0,
        unit_cost_eur: 0.11,
        color: [0.85, 0.67, 0.25],
        density_g_cm3: DENSITY_BRASS,
    },
    HardwareSpec {
        sku: "ruthex/rx-m2.5x4",
        label: "Ruthex M2.5×4.0 Heat-Set Insert",
        material: "CW614N Brass",
        od_mm: 3.9,
        id_mm: 2.5,
        length_mm: 4.0,
        pilot_d_mm: 3.34,
        clearance_d_mm: 2.8,
        head_d_mm: 3.9,
        head_h_mm: 4.0,
        unit_cost_eur: 0.12,
        color: [0.85, 0.67, 0.25],
        density_g_cm3: DENSITY_BRASS,
    },
    HardwareSpec {
        sku: "ruthex/rx-m3x5.7",
        label: "Ruthex M3×5.7 Heat-Set Insert",
        material: "CW614N Brass",
        od_mm: 4.6,
        id_mm: 3.0,
        length_mm: 5.7,
        pilot_d_mm: 4.14,
        clearance_d_mm: 3.4,
        head_d_mm: 4.6,
        head_h_mm: 5.7,
        unit_cost_eur: 0.14,
        color: [0.85, 0.67, 0.25],
        density_g_cm3: DENSITY_BRASS,
    },
    HardwareSpec {
        sku: "ruthex/rx-m4x8.1",
        label: "Ruthex M4×8.1 Heat-Set Insert",
        material: "CW614N Brass",
        od_mm: 6.3,
        id_mm: 4.0,
        length_mm: 8.1,
        pilot_d_mm: 5.74,
        clearance_d_mm: 4.5,
        head_d_mm: 6.3,
        head_h_mm: 8.1,
        unit_cost_eur: 0.19,
        color: [0.85, 0.67, 0.25],
        density_g_cm3: DENSITY_BRASS,
    },
    HardwareSpec {
        sku: "ruthex/rx-m5x9.5",
        label: "Ruthex M5×9.5 Heat-Set Insert",
        material: "CW614N Brass",
        od_mm: 7.1,
        id_mm: 5.0,
        length_mm: 9.5,
        pilot_d_mm: 6.54,
        clearance_d_mm: 5.5,
        head_d_mm: 7.1,
        head_h_mm: 9.5,
        unit_cost_eur: 0.24,
        color: [0.85, 0.67, 0.25],
        density_g_cm3: DENSITY_BRASS,
    },
    HardwareSpec {
        sku: "din912/m3x10",
        label: "M3×10 Socket Head Cap Screw",
        material: "12.9 Oxide Steel",
        od_mm: 3.0,
        id_mm: 0.0,
        length_mm: 10.0,
        pilot_d_mm: 3.3,
        clearance_d_mm: 3.4,
        head_d_mm: 5.5,
        head_h_mm: 3.0,
        unit_cost_eur: 0.12,
        color: [0.22, 0.24, 0.28],
        density_g_cm3: DENSITY_STEEL,
    },
    HardwareSpec {
        sku: "din912/m3x20",
        label: "M3×20 Socket Head Cap Screw",
        material: "12.9 Oxide Steel",
        od_mm: 3.0,
        id_mm: 0.0,
        length_mm: 20.0,
        pilot_d_mm: 3.3,
        clearance_d_mm: 3.4,
        head_d_mm: 5.5,
        head_h_mm: 3.0,
        unit_cost_eur: 0.14,
        color: [0.22, 0.24, 0.28],
        density_g_cm3: DENSITY_STEEL,
    },
    HardwareSpec {
        sku: "din912/m4x12",
        label: "M4×12 Socket Head Cap Screw",
        material: "12.9 Oxide Steel",
        od_mm: 4.0,
        id_mm: 0.0,
        length_mm: 12.0,
        pilot_d_mm: 4.4,
        clearance_d_mm: 4.5,
        head_d_mm: 7.0,
        head_h_mm: 4.0,
        unit_cost_eur: 0.18,
        color: [0.22, 0.24, 0.28],
        density_g_cm3: DENSITY_STEEL,
    },
    HardwareSpec {
        sku: "din912/m5x16",
        label: "M5×16 Socket Head Cap Screw",
        material: "12.9 Oxide Steel",
        od_mm: 5.0,
        id_mm: 0.0,
        length_mm: 16.0,
        pilot_d_mm: 5.4,
        clearance_d_mm: 5.5,
        head_d_mm: 8.5,
        head_h_mm: 5.0,
        unit_cost_eur: 0.22,
        color: [0.22, 0.24, 0.28],
        density_g_cm3: DENSITY_STEEL,
    },
    HardwareSpec {
        sku: "magnet/n52-6x3",
        label: "N52 Ø6×3 mm Neodymium Disc Magnet",
        material: "NdFeB N52 (NiCuNi)",
        od_mm: 6.0,
        id_mm: 0.0,
        length_mm: 3.0,
        pilot_d_mm: 6.24,
        clearance_d_mm: 6.30,
        head_d_mm: 6.0,
        head_h_mm: 3.0,
        unit_cost_eur: 0.25,
        color: [0.82, 0.85, 0.89],
        density_g_cm3: DENSITY_NDFEB,
    },
    HardwareSpec {
        sku: "magnet/n52-8x3",
        label: "N52 Ø8×3 mm Neodymium Disc Magnet",
        material: "NdFeB N52 (NiCuNi)",
        od_mm: 8.0,
        id_mm: 0.0,
        length_mm: 3.0,
        pilot_d_mm: 8.24,
        clearance_d_mm: 8.30,
        head_d_mm: 8.0,
        head_h_mm: 3.0,
        unit_cost_eur: 0.35,
        color: [0.82, 0.85, 0.89],
        density_g_cm3: DENSITY_NDFEB,
    },
    #[allow(clippy::approx_constant)]
    HardwareSpec {
        sku: "din6325/d3x16-steel",
        label: "DIN 6325 Ø3×16 Hardened Steel Dowel Pin",
        material: "Hardened Steel",
        od_mm: 3.0,
        id_mm: 0.0,
        length_mm: 16.0,
        pilot_d_mm: 3.14,
        clearance_d_mm: 3.2,
        head_d_mm: 3.0,
        head_h_mm: 16.0,
        unit_cost_eur: 0.16,
        color: [0.76, 0.78, 0.82],
        density_g_cm3: DENSITY_STEEL,
    },
];

const TOLERANCE_META: &[BuiltinToleranceMeta] = &[
    BuiltinToleranceMeta {
        sku: "skf/608-2rs",
        category: "bearing",
        fit_class: "snug_press",
        od: ToleranceBand::new(22.000, 21.991, 22.000),
        id: ToleranceBand::new(8.000, 7.992, 8.000),
        length: ToleranceBand::new(7.00, 6.88, 7.00),
        head_d: ToleranceBand::new(22.000, 21.991, 22.000),
        head_h: ToleranceBand::new(7.00, 6.88, 7.00),
        recommended_bore: ToleranceBand::new(22.08, 22.04, 22.24),
        min_depth_mm: 7.0,
        lead_in_chamfer_mm: 0.5,
        min_surrounding_wall_mm: 3.0,
        tool_access_mm: 20.0,
    },
    BuiltinToleranceMeta {
        sku: "skf/623-2rs",
        category: "bearing",
        fit_class: "snug_press",
        od: ToleranceBand::new(10.000, 9.992, 10.000),
        id: ToleranceBand::new(3.000, 2.992, 3.000),
        length: ToleranceBand::new(4.00, 3.88, 4.00),
        head_d: ToleranceBand::new(10.000, 9.992, 10.000),
        head_h: ToleranceBand::new(4.00, 3.88, 4.00),
        recommended_bore: ToleranceBand::new(10.08, 10.04, 10.22),
        min_depth_mm: 4.0,
        lead_in_chamfer_mm: 0.4,
        min_surrounding_wall_mm: 2.4,
        tool_access_mm: 15.0,
    },
    BuiltinToleranceMeta {
        sku: "ruthex/rx-m2x4",
        category: "insert",
        fit_class: "heat_set",
        od: ToleranceBand::new(3.60, 3.55, 3.65),
        id: ToleranceBand::new(2.00, 1.95, 2.05),
        length: ToleranceBand::new(4.00, 3.90, 4.10),
        head_d: ToleranceBand::new(3.60, 3.55, 3.65),
        head_h: ToleranceBand::new(4.00, 3.90, 4.10),
        recommended_bore: ToleranceBand::new(3.20, 3.10, 3.35),
        min_depth_mm: 5.0,
        lead_in_chamfer_mm: 0.4,
        min_surrounding_wall_mm: 1.6,
        tool_access_mm: 10.0,
    },
    BuiltinToleranceMeta {
        sku: "ruthex/rx-m2.5x4",
        category: "insert",
        fit_class: "heat_set",
        od: ToleranceBand::new(3.90, 3.85, 3.95),
        id: ToleranceBand::new(2.50, 2.45, 2.55),
        length: ToleranceBand::new(4.00, 3.90, 4.10),
        head_d: ToleranceBand::new(3.90, 3.85, 3.95),
        head_h: ToleranceBand::new(4.00, 3.90, 4.10),
        recommended_bore: ToleranceBand::new(3.20, 3.10, 3.35),
        min_depth_mm: 5.0,
        lead_in_chamfer_mm: 0.4,
        min_surrounding_wall_mm: 1.6,
        tool_access_mm: 10.0,
    },
    BuiltinToleranceMeta {
        sku: "ruthex/rx-m3x5.7",
        category: "insert",
        fit_class: "heat_set",
        od: ToleranceBand::new(4.60, 4.55, 4.65),
        id: ToleranceBand::new(3.00, 2.95, 3.05),
        length: ToleranceBand::new(5.70, 5.60, 5.80),
        head_d: ToleranceBand::new(4.60, 4.55, 4.65),
        head_h: ToleranceBand::new(5.70, 5.60, 5.80),
        recommended_bore: ToleranceBand::new(4.00, 3.85, 4.15),
        min_depth_mm: 6.7,
        lead_in_chamfer_mm: 0.5,
        min_surrounding_wall_mm: 1.8,
        tool_access_mm: 12.0,
    },
    BuiltinToleranceMeta {
        sku: "ruthex/rx-m4x8.1",
        category: "insert",
        fit_class: "heat_set",
        od: ToleranceBand::new(6.30, 6.22, 6.38),
        id: ToleranceBand::new(4.00, 3.94, 4.06),
        length: ToleranceBand::new(8.10, 8.00, 8.20),
        head_d: ToleranceBand::new(6.30, 6.22, 6.38),
        head_h: ToleranceBand::new(8.10, 8.00, 8.20),
        recommended_bore: ToleranceBand::new(5.60, 5.45, 5.75),
        min_depth_mm: 9.1,
        lead_in_chamfer_mm: 0.6,
        min_surrounding_wall_mm: 2.1,
        tool_access_mm: 14.0,
    },
    BuiltinToleranceMeta {
        sku: "ruthex/rx-m5x9.5",
        category: "insert",
        fit_class: "heat_set",
        od: ToleranceBand::new(7.10, 7.02, 7.18),
        id: ToleranceBand::new(5.00, 4.94, 5.06),
        length: ToleranceBand::new(9.50, 9.40, 9.60),
        head_d: ToleranceBand::new(7.10, 7.02, 7.18),
        head_h: ToleranceBand::new(9.50, 9.40, 9.60),
        recommended_bore: ToleranceBand::new(6.40, 6.25, 6.55),
        min_depth_mm: 10.5,
        lead_in_chamfer_mm: 0.7,
        min_surrounding_wall_mm: 2.4,
        tool_access_mm: 16.0,
    },
    BuiltinToleranceMeta {
        sku: "din912/m3x10",
        category: "screw",
        fit_class: "clearance",
        od: ToleranceBand::new(3.00, 2.86, 3.00),
        id: ToleranceBand::exact(0.0),
        length: ToleranceBand::new(10.00, 9.71, 10.29),
        head_d: ToleranceBand::new(5.50, 5.32, 5.50),
        head_h: ToleranceBand::new(3.00, 2.86, 3.00),
        recommended_bore: ToleranceBand::new(3.30, 3.12, 3.60),
        min_depth_mm: 4.0,
        lead_in_chamfer_mm: 0.3,
        min_surrounding_wall_mm: 1.6,
        tool_access_mm: 25.0,
    },
    BuiltinToleranceMeta {
        sku: "din912/m3x20",
        category: "screw",
        fit_class: "clearance",
        od: ToleranceBand::new(3.00, 2.86, 3.00),
        id: ToleranceBand::exact(0.0),
        length: ToleranceBand::new(20.00, 19.58, 20.42),
        head_d: ToleranceBand::new(5.50, 5.32, 5.50),
        head_h: ToleranceBand::new(3.00, 2.86, 3.00),
        recommended_bore: ToleranceBand::new(3.30, 3.12, 3.60),
        min_depth_mm: 6.0,
        lead_in_chamfer_mm: 0.3,
        min_surrounding_wall_mm: 1.6,
        tool_access_mm: 25.0,
    },
    BuiltinToleranceMeta {
        sku: "din912/m4x12",
        category: "screw",
        fit_class: "clearance",
        od: ToleranceBand::new(4.00, 3.82, 4.00),
        id: ToleranceBand::exact(0.0),
        length: ToleranceBand::new(12.00, 11.65, 12.35),
        head_d: ToleranceBand::new(7.00, 6.78, 7.00),
        head_h: ToleranceBand::new(4.00, 3.82, 4.00),
        recommended_bore: ToleranceBand::new(4.35, 4.15, 4.65),
        min_depth_mm: 5.0,
        lead_in_chamfer_mm: 0.4,
        min_surrounding_wall_mm: 1.8,
        tool_access_mm: 30.0,
    },
    BuiltinToleranceMeta {
        sku: "din912/m5x16",
        category: "screw",
        fit_class: "clearance",
        od: ToleranceBand::new(5.00, 4.82, 5.00),
        id: ToleranceBand::exact(0.0),
        length: ToleranceBand::new(16.00, 15.65, 16.35),
        head_d: ToleranceBand::new(8.50, 8.28, 8.50),
        head_h: ToleranceBand::new(5.00, 4.82, 5.00),
        recommended_bore: ToleranceBand::new(5.40, 5.15, 5.70),
        min_depth_mm: 6.0,
        lead_in_chamfer_mm: 0.5,
        min_surrounding_wall_mm: 2.0,
        tool_access_mm: 35.0,
    },
    BuiltinToleranceMeta {
        sku: "magnet/n52-6x3",
        category: "magnet",
        fit_class: "press_pocket",
        od: ToleranceBand::new(6.00, 5.95, 6.05),
        id: ToleranceBand::exact(0.0),
        length: ToleranceBand::new(3.00, 2.95, 3.05),
        head_d: ToleranceBand::new(6.00, 5.95, 6.05),
        head_h: ToleranceBand::new(3.00, 2.95, 3.05),
        recommended_bore: ToleranceBand::new(6.10, 6.02, 6.24),
        min_depth_mm: 3.05,
        lead_in_chamfer_mm: 0.3,
        min_surrounding_wall_mm: 1.6,
        tool_access_mm: 12.0,
    },
    BuiltinToleranceMeta {
        sku: "magnet/n52-8x3",
        category: "magnet",
        fit_class: "press_pocket",
        od: ToleranceBand::new(8.00, 7.95, 8.05),
        id: ToleranceBand::exact(0.0),
        length: ToleranceBand::new(3.00, 2.95, 3.05),
        head_d: ToleranceBand::new(8.00, 7.95, 8.05),
        head_h: ToleranceBand::new(3.00, 2.95, 3.05),
        recommended_bore: ToleranceBand::new(8.10, 8.02, 8.24),
        min_depth_mm: 3.05,
        lead_in_chamfer_mm: 0.3,
        min_surrounding_wall_mm: 1.6,
        tool_access_mm: 12.0,
    },
    BuiltinToleranceMeta {
        sku: "din6325/d3x16-steel",
        category: "pin",
        fit_class: "transition_pin",
        od: ToleranceBand::new(3.000, 3.002, 3.008),
        id: ToleranceBand::exact(0.0),
        length: ToleranceBand::new(16.00, 15.75, 16.25),
        head_d: ToleranceBand::new(3.000, 3.002, 3.008),
        head_h: ToleranceBand::new(16.00, 15.75, 16.25),
        recommended_bore: ToleranceBand::new(3.04, 2.98, 3.16),
        min_depth_mm: 6.0,
        lead_in_chamfer_mm: 0.3,
        min_surrounding_wall_mm: 1.6,
        tool_access_mm: 18.0,
    },
];

pub fn all_hardware_specs() -> &'static [HardwareSpec] {
    CATALOG
}

pub fn lookup_sku(sku: &str) -> Option<&'static HardwareSpec> {
    let norm = sku.trim().to_ascii_lowercase();
    CATALOG.iter().find(|s| s.sku == norm)
}

/// Alias for [`lookup_sku`] resolving all built-in Open Hardware Pack SKUs.
pub fn lookup_hardware(sku: &str) -> Option<&'static HardwareSpec> {
    lookup_sku(sku)
}

/// Find a hardware pack entry by normalized SKU inside a merged pack list.
pub fn lookup_pack_entry<'a>(
    packs: &'a [HardwarePackEntry],
    sku: &str,
) -> Option<&'a HardwarePackEntry> {
    let norm = sku.trim().to_ascii_lowercase();
    packs.iter().find(|e| e.sku.eq_ignore_ascii_case(&norm))
}

impl HardwareSpec {
    /// Whether this SKU is a heat-set threaded insert.
    pub fn is_insert(&self) -> bool {
        self.sku.starts_with("ruthex/")
    }

    /// Whether this SKU is a socket head cap screw.
    pub fn is_screw(&self) -> bool {
        self.sku.starts_with("din912/")
    }

    /// Whether this SKU is a bearing.
    pub fn is_bearing(&self) -> bool {
        self.sku.starts_with("skf/")
    }

    /// Whether this SKU is a disc magnet.
    pub fn is_magnet(&self) -> bool {
        self.sku.starts_with("magnet/")
    }

    /// Whether this SKU is a precision dowel pin.
    pub fn is_pin(&self) -> bool {
        self.sku.starts_with("din6325/")
    }

    fn tolerance_meta(&self) -> Option<&'static BuiltinToleranceMeta> {
        TOLERANCE_META.iter().find(|m| m.sku == self.sku)
    }

    /// Exact manufacturer outer-diameter tolerance band `[min, max]` in mm.
    pub fn od_tolerance(&self) -> ToleranceBand {
        self.tolerance_meta()
            .map(|m| m.od)
            .unwrap_or_else(|| ToleranceBand::symmetric(self.od_mm, 0.05))
    }

    /// Exact manufacturer inner-diameter tolerance band `[min, max]` in mm.
    pub fn id_tolerance(&self) -> ToleranceBand {
        self.tolerance_meta()
            .map(|m| m.id)
            .unwrap_or_else(|| ToleranceBand::exact(self.id_mm))
    }

    /// Exact manufacturer length tolerance band `[min, max]` in mm.
    pub fn length_tolerance(&self) -> ToleranceBand {
        self.tolerance_meta()
            .map(|m| m.length)
            .unwrap_or_else(|| ToleranceBand::symmetric(self.length_mm, 0.15))
    }

    /// Exact manufacturer head-diameter tolerance band `[min, max]` in mm.
    pub fn head_d_tolerance(&self) -> ToleranceBand {
        self.tolerance_meta()
            .map(|m| m.head_d)
            .unwrap_or_else(|| ToleranceBand::symmetric(self.head_d_mm, 0.10))
    }

    /// Exact manufacturer head-height tolerance band `[min, max]` in mm.
    pub fn head_h_tolerance(&self) -> ToleranceBand {
        self.tolerance_meta()
            .map(|m| m.head_h)
            .unwrap_or_else(|| ToleranceBand::symmetric(self.head_h_mm, 0.10))
    }

    /// Recommended FDM mating bore parameters for this SKU.
    pub fn fdm_bore_mating(&self) -> FdmBoreMating {
        if let Some(m) = self.tolerance_meta() {
            FdmBoreMating {
                fit_class: m.fit_class.to_string(),
                recommended_bore_mm: m.recommended_bore,
                min_depth_mm: m.min_depth_mm,
                lead_in_chamfer_mm: m.lead_in_chamfer_mm,
                min_surrounding_wall_mm: m.min_surrounding_wall_mm,
                tool_access_mm: m.tool_access_mm,
            }
        } else {
            let nom = if self.is_screw() {
                self.clearance_d_mm
            } else {
                self.pilot_d_mm
            };
            FdmBoreMating {
                fit_class: "clearance".into(),
                recommended_bore_mm: ToleranceBand::symmetric(nom, 0.15),
                min_depth_mm: self.length_mm,
                lead_in_chamfer_mm: 0.4,
                min_surrounding_wall_mm: 1.6,
                tool_access_mm: 20.0,
            }
        }
    }

    /// Convert this built-in spec to an owned [`HardwarePackEntry`].
    pub fn to_pack_entry(&self) -> HardwarePackEntry {
        let category = self
            .tolerance_meta()
            .map(|m| m.category)
            .unwrap_or_else(|| {
                if self.is_bearing() {
                    "bearing"
                } else if self.is_insert() {
                    "insert"
                } else if self.is_screw() {
                    "screw"
                } else if self.is_magnet() {
                    "magnet"
                } else if self.is_pin() {
                    "pin"
                } else {
                    "hardware"
                }
            });
        HardwarePackEntry {
            schema: HARDWARE_PACK_SCHEMA.to_string(),
            sku: self.sku.to_string(),
            label: self.label.to_string(),
            category: category.to_string(),
            material: self.material.to_string(),
            density_g_cm3: self.density_g_cm3,
            unit_cost_eur: self.unit_cost_eur,
            color: self.color,
            od_mm: self.od_tolerance(),
            id_mm: self.id_tolerance(),
            length_mm: self.length_tolerance(),
            head_d_mm: self.head_d_tolerance(),
            head_h_mm: self.head_h_tolerance(),
            fdm_bore: self.fdm_bore_mating(),
            source_path: None,
        }
    }

    /// Build an exact analytic revolved/cylindrical `BRepSolid` for this hardware SKU,
    /// positioned at `at_pos` and oriented along `axis` (default `+Z`).
    ///
    /// Convention for `at_pos` (entry plane of seat along `axis`):
    /// - Screws (`din912/*`): head sits above `at_pos` (`z in [0.05, head_h + 0.05]`), shank extends
    ///   downward into the bore (`z in [-length, 0.05]`) with slight clearance from `clearance_d_mm`.
    /// - Heat-set inserts (`ruthex/*`): knurled sleeve seats cleanly down into the pilot bore
    ///   (`z in [-length, -0.05]`) with core body diameter clearing `pilot_d_mm`.
    /// - Bearings (`skf/*`): annular race sits centered into the seat (`z in [-length, -0.04]`).
    /// - Magnets (`magnet/*`): chamfered cylindrical disc sits inside pocket (`z in [-length - 0.04, -0.04]`).
    /// - Dowel pins (`din6325/*`): chamfered cylindrical pin extends from `z = -length * 0.5` to `+length * 0.5`.
    pub fn build_brep_solid(&self, name: &str, at_pos: Vec3, axis: Vec3) -> BRepSolid {
        build_hardware_brep_solid(
            name,
            self.sku,
            self.label,
            self.material,
            self.od_mm,
            self.id_mm,
            self.length_mm,
            self.pilot_d_mm,
            self.head_d_mm,
            self.head_h_mm,
            self.color,
            self.density_g_cm3,
            at_pos,
            axis,
        )
    }
}

impl HardwarePackEntry {
    /// Parse a single `parts.hardware/v1` TOML document into a [`HardwarePackEntry`].
    pub fn from_toml(src: &str, source_path: Option<PathBuf>) -> Result<Self, String> {
        let doc = src
            .parse::<DocumentMut>()
            .map_err(|e| format!("invalid TOML in hardware pack: {e}"))?;

        let schema = require_str(&doc, "schema")?;
        if schema != HARDWARE_PACK_SCHEMA {
            return Err(format!(
                "unsupported hardware pack schema `{schema}` (expected `{HARDWARE_PACK_SCHEMA}`)"
            ));
        }

        let sku = require_str(&doc, "sku")?.trim().to_ascii_lowercase();
        if sku.is_empty() {
            return Err("hardware pack entry has empty `sku`".into());
        }
        let label = require_str(&doc, "label")?;
        let category = optional_str(&doc, "category").unwrap_or_else(|| "hardware".to_string());
        let material = optional_str(&doc, "material").unwrap_or_else(|| "Steel".to_string());
        let density_g_cm3 = optional_f32(&doc, "density_g_cm3").unwrap_or(DENSITY_STEEL);
        let unit_cost_eur = optional_f32(&doc, "unit_cost_eur").unwrap_or(0.0);
        let color = parse_color(&doc).unwrap_or([0.65, 0.68, 0.72]);

        let dims = doc
            .get("dimensions")
            .and_then(Item::as_table_like)
            .ok_or_else(|| format!("hardware pack `{sku}` missing `[dimensions]` table"))?;

        let od_mm = parse_tolerance_band(dims.get("od_mm"), "dimensions.od_mm")?;
        let id_mm = dims
            .get("id_mm")
            .map(|it| parse_tolerance_band(Some(it), "dimensions.id_mm"))
            .transpose()?
            .unwrap_or_else(|| ToleranceBand::exact(0.0));
        let length_mm = parse_tolerance_band(dims.get("length_mm"), "dimensions.length_mm")?;
        let head_d_mm = dims
            .get("head_d_mm")
            .map(|it| parse_tolerance_band(Some(it), "dimensions.head_d_mm"))
            .transpose()?
            .unwrap_or(od_mm);
        let head_h_mm = dims
            .get("head_h_mm")
            .map(|it| parse_tolerance_band(Some(it), "dimensions.head_h_mm"))
            .transpose()?
            .unwrap_or(length_mm);

        let mating_tbl = doc
            .get("mating")
            .and_then(Item::as_table_like)
            .ok_or_else(|| format!("hardware pack `{sku}` missing `[mating.fdm_bore]` table"))?;
        let fdm_tbl = mating_tbl
            .get("fdm_bore")
            .and_then(Item::as_table_like)
            .ok_or_else(|| format!("hardware pack `{sku}` missing `[mating.fdm_bore]` table"))?;

        let fit_class = fdm_tbl
            .get("fit_class")
            .and_then(Item::as_str)
            .unwrap_or("clearance")
            .to_string();
        let recommended_bore_mm = parse_tolerance_band(
            fdm_tbl.get("recommended_bore_mm"),
            "mating.fdm_bore.recommended_bore_mm",
        )?;
        let min_depth_mm =
            require_table_f32(fdm_tbl, "min_depth_mm", "mating.fdm_bore.min_depth_mm")?;
        let lead_in_chamfer_mm = require_table_f32(
            fdm_tbl,
            "lead_in_chamfer_mm",
            "mating.fdm_bore.lead_in_chamfer_mm",
        )?;
        let min_surrounding_wall_mm = require_table_f32(
            fdm_tbl,
            "min_surrounding_wall_mm",
            "mating.fdm_bore.min_surrounding_wall_mm",
        )?;
        let tool_access_mm =
            require_table_f32(fdm_tbl, "tool_access_mm", "mating.fdm_bore.tool_access_mm")?;

        Ok(Self {
            schema,
            sku,
            label,
            category,
            material,
            density_g_cm3,
            unit_cost_eur,
            color,
            od_mm,
            id_mm,
            length_mm,
            head_d_mm,
            head_h_mm,
            fdm_bore: FdmBoreMating {
                fit_class,
                recommended_bore_mm,
                min_depth_mm,
                lead_in_chamfer_mm,
                min_surrounding_wall_mm,
                tool_access_mm,
            },
            source_path,
        })
    }

    /// Build an exact analytic `BRepSolid` for this pack entry at `at_pos` along `axis`.
    pub fn build_brep_solid(&self, name: &str, at_pos: Vec3, axis: Vec3) -> BRepSolid {
        let pilot_d = self.fdm_bore.recommended_bore_mm.nominal + 0.14;
        build_hardware_brep_solid(
            name,
            &self.sku,
            &self.label,
            &self.material,
            self.od_mm.nominal,
            self.id_mm.nominal,
            self.length_mm.nominal,
            pilot_d,
            self.head_d_mm.nominal,
            self.head_h_mm.nominal,
            self.color,
            self.density_g_cm3,
            at_pos,
            axis,
        )
    }
}

/// Load all `parts.hardware/v1` `.toml` entries from `dir` (recursing into pack subdirectories).
pub fn load_hardware_pack_dir(dir: &Path) -> Result<Vec<HardwarePackEntry>, String> {
    if !dir.exists() {
        return Err(format!(
            "hardware pack directory does not exist: {}",
            dir.display()
        ));
    }
    let mut toml_files = Vec::new();
    collect_toml_files(dir, &mut toml_files)?;
    toml_files.sort();

    let mut entries = Vec::new();
    for path in toml_files {
        let src = fs::read_to_string(&path)
            .map_err(|e| format!("failed to read {}: {e}", path.display()))?;
        // Only parse files declaring `parts.hardware/v1` schema (skip unrelated TOMLs if any)
        if !src.contains(HARDWARE_PACK_SCHEMA) {
            continue;
        }
        let entry = HardwarePackEntry::from_toml(&src, Some(path.clone()))
            .map_err(|e| format!("{}: {e}", path.display()))?;
        entries.push(entry);
    }
    Ok(entries)
}

/// Load and merge hardware packs offline in precedence order:
/// 1. Built-in starter metric pack (14 SKUs)
/// 2. User config packs (`~/.config/parts/packs/` or `$XDG_CONFIG_HOME/parts/packs/`)
/// 3. Local project packs (`<project_dir>/hardware-packs/` or `./hardware-packs/`)
///
/// Later sources override earlier entries with the same normalized SKU.
pub fn load_all_hardware_packs(project_dir: Option<&Path>) -> Vec<HardwarePackEntry> {
    let mut by_sku: BTreeMap<String, HardwarePackEntry> = BTreeMap::new();

    // 1. Built-in starter pack
    for spec in CATALOG {
        let entry = spec.to_pack_entry();
        by_sku.insert(entry.sku.clone(), entry);
    }

    // 2. User config packs (~/.config/parts/packs/)
    if let Some(user_dir) = user_hardware_packs_dir()
        && user_dir.is_dir()
        && let Ok(entries) = load_hardware_pack_dir(&user_dir)
    {
        for entry in entries {
            by_sku.insert(entry.sku.clone(), entry);
        }
    }

    // 3. Project local packs (./hardware-packs/)
    let local_dir = match project_dir {
        Some(p) => p.join("hardware-packs"),
        None => PathBuf::from("hardware-packs"),
    };
    if local_dir.is_dir()
        && let Ok(entries) = load_hardware_pack_dir(&local_dir)
    {
        for entry in entries {
            by_sku.insert(entry.sku.clone(), entry);
        }
    }

    by_sku.into_values().collect()
}

fn user_hardware_packs_dir() -> Option<PathBuf> {
    if let Ok(xdg) = std::env::var("XDG_CONFIG_HOME")
        && !xdg.trim().is_empty()
    {
        return Some(PathBuf::from(xdg).join("parts").join("packs"));
    }
    std::env::var("HOME")
        .ok()
        .filter(|h| !h.trim().is_empty())
        .map(|h| PathBuf::from(h).join(".config").join("parts").join("packs"))
}

fn collect_toml_files(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), String> {
    let rd = fs::read_dir(dir).map_err(|e| format!("failed to read dir {}: {e}", dir.display()))?;
    for entry in rd {
        let entry = entry.map_err(|e| format!("dir entry error in {}: {e}", dir.display()))?;
        let path = entry.path();
        if path.is_dir() {
            collect_toml_files(&path, out)?;
        } else if path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("toml"))
        {
            out.push(path);
        }
    }
    Ok(())
}

fn require_str(doc: &DocumentMut, key: &str) -> Result<String, String> {
    doc.get(key)
        .and_then(Item::as_str)
        .map(ToString::to_string)
        .ok_or_else(|| format!("missing string field `{key}`"))
}

fn optional_str(doc: &DocumentMut, key: &str) -> Option<String> {
    doc.get(key).and_then(Item::as_str).map(ToString::to_string)
}

fn item_as_f32(item: &Item) -> Option<f32> {
    if let Some(f) = item.as_float() {
        Some(f as f32)
    } else {
        item.as_integer().map(|i| i as f32)
    }
}

fn optional_f32(doc: &DocumentMut, key: &str) -> Option<f32> {
    doc.get(key).and_then(item_as_f32)
}

fn require_table_f32(
    tbl: &dyn toml_edit::TableLike,
    key: &str,
    full_path: &str,
) -> Result<f32, String> {
    tbl.get(key)
        .and_then(item_as_f32)
        .ok_or_else(|| format!("missing numeric field `{full_path}`"))
}

fn parse_color(doc: &DocumentMut) -> Option<[f32; 3]> {
    let arr = doc.get("color")?.as_array()?;
    if arr.len() < 3 {
        return None;
    }
    let val_f32 = |v: &toml_edit::Value| -> Option<f32> {
        if let Some(f) = v.as_float() {
            Some(f as f32)
        } else {
            v.as_integer().map(|i| i as f32)
        }
    };
    Some([
        val_f32(arr.get(0)?)?,
        val_f32(arr.get(1)?)?,
        val_f32(arr.get(2)?)?,
    ])
}

fn parse_tolerance_band(item: Option<&Item>, field: &str) -> Result<ToleranceBand, String> {
    let item = item.ok_or_else(|| format!("missing tolerance band `{field}`"))?;
    if let Some(v) = item_as_f32(item) {
        return Ok(ToleranceBand::exact(v));
    }
    let tbl = item
        .as_table_like()
        .ok_or_else(|| format!("`{field}` must be a table `{{ nominal, min, max }}`"))?;
    let nominal = require_table_f32(tbl, "nominal", &format!("{field}.nominal"))?;
    let min = require_table_f32(tbl, "min", &format!("{field}.min"))?;
    let max = require_table_f32(tbl, "max", &format!("{field}.max"))?;
    if min > max {
        return Err(format!("`{field}` has min ({min}) > max ({max})"));
    }
    Ok(ToleranceBand { nominal, min, max })
}

#[allow(clippy::too_many_arguments)]
fn build_hardware_brep_solid(
    name: &str,
    sku: &str,
    label: &str,
    material: &str,
    od_mm: f32,
    id_mm: f32,
    length_mm: f32,
    pilot_d_mm: f32,
    head_d_mm: f32,
    head_h_mm: f32,
    color: [f32; 3],
    density_g_cm3: f32,
    at_pos: Vec3,
    axis: Vec3,
) -> BRepSolid {
    let is_bearing = sku.starts_with("skf/");
    let is_insert = sku.starts_with("ruthex/");
    let is_screw = sku.starts_with("din912/");
    let is_magnet = sku.starts_with("magnet/");

    let local = if is_bearing {
        let r_in = (id_mm * 0.5).max(1.0);
        let r_out = od_mm * 0.5;
        let c = 0.35_f32.min((r_out - r_in) * 0.15).min(length_mm * 0.15);
        let z0 = -length_mm - 0.04;
        let z1 = -0.04;
        let prof = [
            (r_in + c, z0),
            (r_out - c, z0),
            (r_out, z0 + c),
            (r_out, z1 - c),
            (r_out - c, z1),
            (r_in + c, z1),
            (r_in, z1 - c),
            (r_in, z0 + c),
        ];
        ops::revolve(&prof, 360.0, name).expect("bearing revolve")
    } else if is_insert {
        // Core brass body diameter clears drawn pilot_d_mm by 0.08 mm radially so seated
        // assemblies remain clash-free, while inner thread bore clears matching DIN 912 screw
        // shanks (`od_mm * 0.5 - 0.08`) coaxially with zero false thread-envelope interference.
        let r_core = (pilot_d_mm * 0.5 - 0.08).max(1.15);
        let r_in = (id_mm * 0.5 - 0.04).clamp(0.8, r_core - 0.30);
        let r_groove = (r_core - 0.18).max(r_in + 0.16);
        let r_lead = (r_core - 0.14).max(r_in + 0.18);
        let h = length_mm;
        let z0 = -h - 0.04;
        let prof = [
            (r_in, z0),
            (r_lead, z0),
            (r_lead, z0 + h * 0.20),
            (r_core, z0 + h * 0.26),
            (r_core, z0 + h * 0.50),
            (r_groove, z0 + h * 0.56),
            (r_groove, z0 + h * 0.66),
            (r_core, z0 + h * 0.72),
            (r_core, z0 + h - 0.22),
            (r_lead, z0 + h),
            (r_in, z0 + h),
        ];
        ops::revolve(&prof, 360.0, name).expect("insert revolve")
    } else if is_screw {
        let r_shank = (od_mm * 0.5 - 0.08).max(0.8);
        let r_head = (head_d_mm * 0.5 - 0.05).max(r_shank + 0.5);
        let head_h = head_h_mm;
        let shank_l = length_mm;
        let z_seat = 0.05;
        let prof = [
            (0.0, z_seat - shank_l),
            (r_shank - 0.25, z_seat - shank_l),
            (r_shank, z_seat - shank_l + 0.25),
            (r_shank, z_seat),
            (r_head, z_seat),
            (r_head, z_seat + head_h - 0.25),
            (r_head - 0.25, z_seat + head_h),
            (0.0, z_seat + head_h),
        ];
        ops::revolve(&prof, 360.0, name).expect("screw revolve")
    } else if is_magnet {
        // Chamfered cylindrical neodymium disc seated inside pocket (`z in [-length - 0.04, -0.04]`).
        let r = (od_mm * 0.5 - 0.02).max(0.5);
        let h = length_mm;
        let c = 0.20_f32.min(r * 0.15).min(h * 0.15);
        let z0 = -h - 0.04;
        let z1 = -0.04;
        let prof = [
            (0.0, z0),
            (r - c, z0),
            (r, z0 + c),
            (r, z1 - c),
            (r - c, z1),
            (0.0, z1),
        ];
        ops::revolve(&prof, 360.0, name)
            .unwrap_or_else(|_| ops::cylinder_solid(od_mm, length_mm, name).unwrap())
    } else {
        // Dowel pin or generic cylindrical hardware
        let r = (od_mm * 0.5 - 0.04).max(0.5);
        let h = length_mm;
        let c = 0.30_f32.min(r * 0.25).min(h * 0.1);
        let z0 = -h * 0.5;
        let z1 = h * 0.5;
        let prof = [
            (0.0, z0),
            (r - c, z0),
            (r, z0 + c),
            (r, z1 - c),
            (r - c, z1),
            (0.0, z1),
        ];
        ops::revolve(&prof, 360.0, name)
            .unwrap_or_else(|_| ops::cylinder_solid(od_mm, length_mm, name).unwrap())
    };

    let oriented = orient_from_z(&local, axis);
    let placed = ops::translate(&oriented, at_pos.x, at_pos.y, at_pos.z);
    let explode = if axis.len() > 1e-5 {
        axis.normalize().scale(22.0)
    } else {
        Vec3::new(0.0, 0.0, 22.0)
    };
    placed.with_meta(
        label,
        material,
        PartKind::Bought {
            sku: sku.to_string(),
        },
        color,
        explode,
        density_g_cm3,
    )
}

fn orient_from_z(solid: &BRepSolid, axis: Vec3) -> BRepSolid {
    let ax = if axis.len() > 1e-5 {
        axis.normalize()
    } else {
        Vec3::Z
    };
    if ax.z > 0.999 {
        solid.clone()
    } else if ax.z < -0.999 {
        ops::rotate_xyz(solid, 180.0, 0.0, 0.0)
    } else if ax.x > 0.999 {
        ops::rotate_xyz(solid, 0.0, 90.0, 0.0)
    } else if ax.x < -0.999 {
        ops::rotate_xyz(solid, 0.0, -90.0, 0.0)
    } else if ax.y > 0.999 {
        ops::rotate_xyz(solid, -90.0, 0.0, 0.0)
    } else if ax.y < -0.999 {
        ops::rotate_xyz(solid, 90.0, 0.0, 0.0)
    } else {
        // General orientation using spherical angles (theta around Y, phi around Z)
        let tilt_deg = ax.z.clamp(-1.0, 1.0).acos().to_degrees();
        let yaw_deg = ax.y.atan2(ax.x).to_degrees();
        let s1 = ops::rotate_xyz(solid, 0.0, tilt_deg, 0.0);
        ops::rotate_xyz(&s1, 0.0, 0.0, yaw_deg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL_14_SKUS: &[&str] = &[
        "ruthex/rx-m2x4",
        "ruthex/rx-m2.5x4",
        "ruthex/rx-m3x5.7",
        "ruthex/rx-m4x8.1",
        "ruthex/rx-m5x9.5",
        "din912/m3x10",
        "din912/m3x20",
        "din912/m4x12",
        "din912/m5x16",
        "magnet/n52-6x3",
        "magnet/n52-8x3",
        "skf/608-2rs",
        "skf/623-2rs",
        "din6325/d3x16-steel",
    ];

    #[test]
    fn all_14_skus_resolve_and_build_watertight_breps() {
        assert_eq!(all_hardware_specs().len(), 14);
        for &sku in ALL_14_SKUS {
            let spec = lookup_hardware(sku).unwrap_or_else(|| panic!("missing SKU {sku}"));
            assert_eq!(lookup_sku(sku).unwrap().sku, sku);
            let od = spec.od_tolerance();
            assert!(od.min <= od.max && od.nominal > 0.0);
            let solid = spec.build_brep_solid("test_hw", Vec3::ZERO, Vec3::Z);
            let mesh = ops::combine_solids("hw_test", &[solid], 0.08);
            assert!(
                mesh.watertight && !mesh.indices.is_empty(),
                "SKU {sku} produced non-watertight B-rep"
            );
        }
    }

    #[test]
    fn load_core_metric_hardware_pack_dir_and_merge_offline() {
        let workspace_root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap();
        let pack_dir = workspace_root.join("hardware-packs").join("core-metric");
        let entries = load_hardware_pack_dir(&pack_dir)
            .unwrap_or_else(|e| panic!("failed to load {}: {e}", pack_dir.display()));
        assert_eq!(entries.len(), 14, "expected all 14 core-metric TOML files");

        for &sku in ALL_14_SKUS {
            let entry = lookup_pack_entry(&entries, sku)
                .unwrap_or_else(|| panic!("missing pack entry for {sku}"));
            assert_eq!(entry.schema, HARDWARE_PACK_SCHEMA);
            assert!(
                entry.fdm_bore.recommended_bore_mm.min <= entry.fdm_bore.recommended_bore_mm.max
            );
            assert!(entry.fdm_bore.min_surrounding_wall_mm >= 1.5);
            assert!(entry.fdm_bore.tool_access_mm > 0.0);
        }

        let merged = load_all_hardware_packs(Some(workspace_root));
        assert!(merged.len() >= 14);
        let skf = lookup_pack_entry(&merged, "skf/608-2rs").unwrap();
        assert!((skf.od_mm.min - 21.991).abs() < 1e-4);
        assert!((skf.od_mm.max - 22.000).abs() < 1e-4);
        assert!(skf.source_path.is_some());
    }
}
