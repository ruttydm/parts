//! Cradle-to-gate screening. Freight is charged on finished mass. Recoverable
//! CNC aluminum chips receive only the secondary stock value of 2.1 kg/kg,
//! capped by the blend factor. No end-of-life or use-phase credits.
use super::{EmissionUnit, Item, Material, diagnostic, inventory};
use crate::{CheckItem, DiagnosticCode};
use parts_geom::SceneMesh;
use parts_lang::{PartDoc, lookup_sku};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Grid {
    EuAvg,
    UsAvg,
    LowCarbon,
    CoalHeavy,
}
impl Grid {
    pub fn kg_co2e_per_kwh(self) -> f64 {
        match self {
            Self::EuAvg => 0.25,
            Self::UsAvg => 0.39,
            Self::LowCarbon => 0.05,
            Self::CoalHeavy => 0.70,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FreightMode {
    Ocean,
    Rail,
    Truck,
    Air,
}
impl FreightMode {
    /// Scenario assumptions of 10, 25, 100 and 600 g CO2e per tonne-km.
    pub fn kg_co2e_per_kg_km(self) -> f64 {
        match self {
            Self::Ocean => 0.000010,
            Self::Rail => 0.000025,
            Self::Truck => 0.000100,
            Self::Air => 0.000600,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct FreightLeg {
    pub mode: FreightMode,
    pub distance_km: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Process {
    Cnc,
    SheetMetal,
    Fdm,
    Sls,
    Purchased,
    Other,
}

#[derive(Debug, Default, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct LcaPartInput {
    pub material: Option<Material>,
    pub process: Option<Process>,
    /// All quantities per unit, including for multi-unit purchase lines.
    pub mass_kg: Option<f64>,
    pub board_area_cm2: Option<f64>,
    pub capacity_kwh: Option<f64>,
    pub electricity_kwh: Option<f64>,
    pub recycled_aluminum_fraction: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct LcaSpec {
    pub recycled_aluminum_fraction: f64,
    pub cnc_buy_to_fly: f64,
    pub chip_recovery_fraction: f64,
    pub sheet_blank_ratio: f64,
    pub grid: Grid,
    /// Screening intensities used only if measured kWh is unavailable.
    pub fdm_kwh_per_kg: f64,
    pub sls_kwh_per_kg: f64,
    pub freight: Vec<FreightLeg>,
    /// Overrides by instance name, purchase alias, or SKU, in that order.
    pub parts: BTreeMap<String, LcaPartInput>,
}

impl Default for LcaSpec {
    fn default() -> Self {
        Self {
            recycled_aluminum_fraction: 0.,
            cnc_buy_to_fly: 3.5,
            chip_recovery_fraction: 0.8,
            sheet_blank_ratio: 1.25,
            grid: Grid::EuAvg,
            fdm_kwh_per_kg: 10.,
            sls_kwh_per_kg: 25.,
            freight: Vec::new(),
            parts: BTreeMap::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LcaPartRow {
    pub part: String,
    pub sku: Option<String>,
    pub qty: u32,
    pub material: Option<Material>,
    pub process: Process,
    pub mass_kg: f64,
    pub stock_kg: f64,
    pub recycled_aluminum_fraction: f64,
    pub unit: Option<EmissionUnit>,
    pub units: f64,
    pub kg_co2e_per_unit: f64,
    /// Gross stock, before subtracting chip_credit_kg_co2e.
    pub material_kg_co2e: f64,
    pub chip_credit_kg_co2e: f64,
    pub electricity_kwh: f64,
    pub energy_kg_co2e: f64,
    pub transport_kg_co2e: f64,
    pub kg_co2e: f64,
    pub assumptions: Vec<String>,
}

#[derive(Debug, Default, Clone, Serialize, Deserialize)]
pub struct LcaReport {
    pub rows: Vec<LcaPartRow>,
    /// Subtotal of known contributions when diagnostics are present.
    pub total_kg_co2e: f64,
    pub transport_kg_co2e: f64,
    pub hotspot: Option<String>,
    pub reduction_lever: Option<String>,
    pub diagnostics: Vec<CheckItem>,
}

fn infer_process(item: &Item<'_>, material: Option<Material>) -> Process {
    if item.sku.is_some() {
        return Process::Purchased;
    }
    let text = item.description();
    if text.contains("sheet") || material == Some(Material::SheetAluminum5052) {
        Process::SheetMetal
    } else if text.contains("cnc") {
        Process::Cnc
    } else if text.contains("sls") {
        Process::Sls
    } else if matches!(
        material,
        Some(
            Material::Petg
                | Material::Pla
                | Material::AbsAsa
                | Material::Pa12
                | Material::Pa12Cf
                | Material::Tpu
        )
    ) {
        Process::Fdm
    } else {
        Process::Other
    }
}

/// Nominal hollow cylinder + optional solid screw head, mm³ to kg.
/// Only used for catalog units missing a mesh.
fn catalog_mass(s: &parts_lang::HardwareSpec) -> f64 {
    let shaft = (s.od_mm.powi(2) - s.id_mm.powi(2)) * s.length_mm;
    let head = if s.is_screw() {
        s.head_d_mm.powi(2) * s.head_h_mm
    } else {
        0.
    };
    std::f64::consts::FRAC_PI_4 * f64::from((shaft + head) * s.density_g_cm3) * 1e-6
}

fn board_area(item: &Item<'_>) -> Option<f64> {
    let mut size = item.part?.bounds.size().to_array();
    size.sort_by(f32::total_cmp);
    Some(f64::from(size[2]) * f64::from(size[1]) / 100.)
}

fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.
}
fn nonnegative(v: f64) -> bool {
    v.is_finite() && v >= 0.
}
fn fraction(v: f64) -> bool {
    (0.0..=1.0).contains(&v)
}

fn row(
    doc: &PartDoc,
    item: &Item<'_>,
    spec: &LcaSpec,
    input: &LcaPartInput,
    diagnostics: &mut Vec<CheckItem>,
) -> LcaPartRow {
    let mut assumptions = Vec::new();
    let mut issue =
        |code, why: &str| diagnostics.push(diagnostic(code, format!("{}: {why}", item.name)));
    let catalog = item.sku.and_then(lookup_sku);
    let raw = item
        .part
        .map(|p| p.material.as_str())
        .filter(|s| !s.trim().is_empty())
        .or_else(|| catalog.map(|s| s.material))
        .unwrap_or(if item.sku.is_none() {
            &doc.material
        } else {
            ""
        });
    let material = input
        .material
        .or_else(|| Material::recognize(raw))
        .or_else(|| Material::recognize(&item.description()));
    if material == Some(Material::GlassFilledPbt) {
        assumptions.push(
            "PBT-GF30 proxy for the full part mass (Technoform EPD-TIP-GB-20.0 A1–A3)".into(),
        );
    }
    if material == Some(Material::NdFeB) {
        assumptions
            .push("Generic NdFeB magnet proxy (J. Cleaner Production, S0959652620353397)".into());
    }
    if material.is_none() {
        issue(
            DiagnosticCode::Approx,
            &format!("No emission factor for '{raw}'"),
        );
    }
    let process = input
        .process
        .unwrap_or_else(|| infer_process(item, material));
    let qty = f64::from(item.qty);
    let mass = input
        .mass_kg
        .or_else(|| item.part.map(|p| f64::from(p.mass_g) / 1000.))
        .or_else(|| {
            catalog.map(|s| {
                assumptions.push("Nominal hardware catalog mass".into());
                catalog_mass(s)
            })
        });
    let mass_kg = mass.filter(|v| positive(*v)).unwrap_or_else(|| {
        issue(DiagnosticCode::Unit, "Missing or invalid unit mass (kg)");
        0.
    }) * qty;
    let ratio = match process {
        Process::Cnc => spec.cnc_buy_to_fly,
        Process::SheetMetal => spec.sheet_blank_ratio,
        _ => 1.,
    };
    let stock_kg = mass_kg * ratio;
    let unit = material.map(Material::unit);
    let units = match unit {
        Some(EmissionUnit::Kilogram) => stock_kg,
        Some(EmissionUnit::SquareCentimeter) => {
            input
                .board_area_cm2
                .or_else(|| {
                    assumptions.push("PCB area from two largest bounding dimensions".into());
                    board_area(item)
                })
                .filter(|v| positive(*v))
                .unwrap_or_else(|| {
                    issue(DiagnosticCode::Unit, "Missing or invalid board area (cm²)");
                    0.
                })
                * qty
        }
        Some(EmissionUnit::KilowattHour) => {
            input
                .capacity_kwh
                .filter(|v| positive(*v))
                .unwrap_or_else(|| {
                    issue(
                        DiagnosticCode::Unit,
                        "Missing or invalid cell capacity (kWh)",
                    );
                    0.
                })
                * qty
        }
        None => 0.,
    };
    let aluminum = material.is_some_and(Material::aluminum);
    let recycled = if material == Some(Material::RecycledAluminum) {
        1.
    } else if aluminum {
        input
            .recycled_aluminum_fraction
            .unwrap_or(spec.recycled_aluminum_fraction)
    } else {
        0.
    };
    let recycled = if fraction(recycled) {
        recycled
    } else {
        issue(DiagnosticCode::Unit, "Recycled fraction must be in 0..1");
        0.
    };
    let secondary = Material::RecycledAluminum.factor();
    let factor = material.map_or(0., Material::factor) * (1. - recycled) + secondary * recycled;
    let material_kg_co2e = units * factor;
    let chip_credit_kg_co2e = if process == Process::Cnc && aluminum {
        (stock_kg - mass_kg) * spec.chip_recovery_fraction * secondary
    } else {
        0.
    };
    let electricity_kwh = match input.electricity_kwh {
        Some(kwh) if nonnegative(kwh) => kwh * qty,
        Some(_) => {
            issue(DiagnosticCode::Unit, "Invalid electricity (kWh)");
            0.
        }
        None => match process {
            Process::Fdm | Process::Sls => {
                let intensity = if process == Process::Fdm {
                    spec.fdm_kwh_per_kg
                } else {
                    spec.sls_kwh_per_kg
                };
                assumptions.push(format!("Estimated print energy {intensity} kWh/kg"));
                mass_kg * intensity
            }
            _ => 0.,
        },
    };
    let energy_kg_co2e = electricity_kwh * spec.grid.kg_co2e_per_kwh();
    let transport_kg_co2e = spec
        .freight
        .iter()
        .map(|leg| mass_kg * leg.distance_km * leg.mode.kg_co2e_per_kg_km())
        .sum::<f64>();
    LcaPartRow {
        part: item.name.clone(),
        sku: item.sku.map(String::from),
        qty: item.qty,
        material,
        process,
        mass_kg,
        stock_kg,
        recycled_aluminum_fraction: recycled,
        unit,
        units,
        kg_co2e_per_unit: factor,
        material_kg_co2e,
        chip_credit_kg_co2e,
        electricity_kwh,
        energy_kg_co2e,
        transport_kg_co2e,
        kg_co2e: material_kg_co2e - chip_credit_kg_co2e + energy_kg_co2e + transport_kg_co2e,
        assumptions,
    }
}

// Compare single, independent changes against the same BOM total.
fn lever(report: &LcaReport, spec: &LcaSpec) -> Option<String> {
    let mut best = 0.;
    let mut action = String::new();
    let mut consider = |cut: f64, label: String| {
        if cut > best {
            best = cut;
            action = label;
        }
    };
    for row in &report.rows {
        if let Some(m) = row.material.filter(|m| m.aluminum()) {
            consider(
                row.stock_kg
                    * (0.8 - row.recycled_aluminum_fraction)
                    * (m.factor() - Material::RecycledAluminum.factor()),
                format!("Switching {} to 80% recycled Al", row.part),
            );
        }
        consider(
            row.electricity_kwh * (spec.grid.kg_co2e_per_kwh() - Grid::LowCarbon.kg_co2e_per_kwh()),
            format!("Using low-carbon electricity for {}", row.part),
        );
        for leg in &spec.freight {
            consider(
                row.mass_kg
                    * leg.distance_km
                    * (leg.mode.kg_co2e_per_kg_km() - FreightMode::Ocean.kg_co2e_per_kg_km()),
                format!(
                    "Moving {} from {:?} to ocean freight over {} km",
                    row.part, leg.mode, leg.distance_km
                ),
            );
        }
        if row.unit == Some(EmissionUnit::Kilogram) {
            consider(
                0.1 * (row.material_kg_co2e - row.chip_credit_kg_co2e + row.transport_kg_co2e),
                format!(
                    "Reducing {} finished mass and stock by 10% at fixed kWh",
                    row.part
                ),
            );
        }
    }
    (best > 0.).then(|| {
        format!(
            "{action} cuts {best:.3} kg CO2e (−{:.1}% of BOM)",
            100. * best / report.total_kg_co2e
        )
    })
}

pub fn analyze_carbon_lca(doc: &PartDoc, mesh: &SceneMesh, spec: &LcaSpec) -> LcaReport {
    let mut report = LcaReport::default();
    let items = inventory(doc, mesh);
    if !fraction(spec.recycled_aluminum_fraction)
        || !fraction(spec.chip_recovery_fraction)
        || [spec.cnc_buy_to_fly, spec.sheet_blank_ratio]
            .iter()
            .any(|v| !v.is_finite() || *v < 1.)
        || !nonnegative(spec.fdm_kwh_per_kg)
        || !nonnegative(spec.sls_kwh_per_kg)
        || spec.freight.iter().any(|leg| !nonnegative(leg.distance_km))
    {
        report.diagnostics.push(diagnostic(
            DiagnosticCode::Unit,
            "Invalid stock ratio, fraction, energy intensity or distance".into(),
        ));
        return report;
    }
    if items.is_empty() {
        report
            .diagnostics
            .push(diagnostic(DiagnosticCode::Ref, "Empty BOM".into()));
    }
    for key in spec.parts.keys() {
        if !items.iter().any(|i| i.matches(key)) {
            report.diagnostics.push(diagnostic(
                DiagnosticCode::Ref,
                format!("Unknown part {key}"),
            ));
        }
    }
    let defaults = LcaPartInput::default();
    for item in &items {
        let input = spec
            .parts
            .get(&item.name)
            .or_else(|| item.purchase.and_then(|b| spec.parts.get(&b.name)))
            .or_else(|| item.sku.and_then(|s| spec.parts.get(s)))
            .unwrap_or(&defaults);
        let line = row(doc, item, spec, input, &mut report.diagnostics);
        report.total_kg_co2e += line.kg_co2e;
        report.transport_kg_co2e += line.transport_kg_co2e;
        report.rows.push(line);
    }
    report.hotspot = report
        .rows
        .iter()
        .filter(|r| r.kg_co2e > 0.)
        .max_by(|a, b| a.kg_co2e.total_cmp(&b.kg_co2e))
        .map(|r| r.part.clone());
    report.reduction_lever = lever(&report, spec);
    report
}
