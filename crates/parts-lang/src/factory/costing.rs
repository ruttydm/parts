//! Parametric should-cost model. Each route is a fixed setup plus a constant
//! expected cost per good unit. Rates are illustrative workshop assumptions.
//! Incompatible processes are shown for comparison but cannot win a bid.
#![forbid(unsafe_code)]
use super::FactoryConfig;
use parts_geom::{Aabb, PartInstance, SceneMesh, SurfaceKind};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FabProcess {
    Fdm,
    Sla,
    Mjf,
    #[serde(rename = "cnc_3_axis")]
    Cnc3Axis,
    #[serde(rename = "cnc_5_axis")]
    Cnc5Axis,
    SheetMetal,
    Pcba,
    InjectionMold,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PartGeometry {
    pub name: String,
    pub bounds: Aabb,
    pub volume_cm3: f64,
    pub surface_area_cm2: f64,
    pub bore_count: u32,
    pub thin_wall_mm: Option<f64>,
    pub min_corner_r_mm: Option<f64>,
    pub material: String,
    pub is_pcb: bool,
}

impl PartGeometry {
    pub fn from_mesh(part: &PartInstance, mesh: &SceneMesh) -> Self {
        let mut area = 0.0;
        let mut bores = 0;
        let mut wall = None::<f64>;
        let mut radius = None::<f64>;
        for face in mesh.faces.iter().filter(|f| f.part_id == part.part_id) {
            area += f64::from(face.area_mm2) / 100.0;
            if let Some(w) = face.min_wall_mm.filter(|&w| w > 0.0) {
                wall = Some(wall.unwrap_or(f64::INFINITY).min(w.into()));
            }
            if let SurfaceKind::Cylinder { radius: r, .. } = face.kind {
                let key = face.path.to_lowercase();
                if ["bore", "hole", "seat", "mount"]
                    .iter()
                    .any(|k| key.contains(k))
                {
                    bores += 1;
                } else if ["corner", "fillet", "pocket"]
                    .iter()
                    .any(|k| key.contains(k))
                {
                    radius = Some(radius.unwrap_or(f64::INFINITY).min(r.into()));
                }
            }
        }
        let material = part.material.to_ascii_lowercase();
        Self {
            name: part.name.clone(),
            bounds: part.bounds,
            volume_cm3: f64::from(part.volume_mm3) / 1000.0,
            surface_area_cm2: area,
            bore_count: bores,
            thin_wall_mm: wall,
            min_corner_r_mm: radius,
            material: part.material.clone(),
            is_pcb: material.contains("fr4")
                || material.contains("fr-4")
                || material.contains("pcb"),
        }
    }

    fn validate(&self) -> Result<(), String> {
        let d = self.bounds.size();
        if !self.bounds.is_valid()
            || [
                self.volume_cm3,
                self.surface_area_cm2,
                d.x.into(),
                d.y.into(),
                d.z.into(),
            ]
            .into_iter()
            .any(|x| !x.is_finite() || x <= 0.0)
            || [self.thin_wall_mm, self.min_corner_r_mm]
                .into_iter()
                .flatten()
                .any(|v| !v.is_finite() || v < 0.0)
        {
            return Err(format!(
                "#APPROX! {} needs finite positive geometry",
                self.name
            ));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ProcessCostBreakdown {
    pub process: FabProcess,
    pub tooling: String,
    pub eligible: bool,
    pub nre_eur: f64,
    pub amortized_nre_eur: f64,
    pub material_eur: f64,
    pub cycle_minutes: f64,
    pub machine_eur: f64,
    pub finishing_eur: f64,
    pub yield_fraction: f64,
    pub scrap_eur: f64,
    pub recurring_eur: f64,
    pub unit_cost_eur: f64,
    pub lead_time_days: u32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DfmCostLever {
    pub part: String,
    pub process: FabProcess,
    pub qty: u32,
    pub action: String,
    pub savings_eur_per_unit: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PartCostEstimate {
    pub part: String,
    pub qty: u32,
    pub processes: Vec<ProcessCostBreakdown>,
    pub best_process: FabProcess,
    pub unit_cost_eur: f64,
    pub nre_eur: f64,
    pub lead_time_days: u32,
    pub levers: Vec<DfmCostLever>,
}

#[derive(Clone, Copy)]
pub(super) struct Route {
    pub process: FabProcess,
    pub tooling: &'static str,
    pub eligible: bool,
    pub nre: f64,
    material: f64,
    minutes: f64,
    machine: f64,
    finish: f64,
    yield_fraction: f64,
    setup_days: u32,
    daily_hours: f64,
    // Optional operation costs permit counterfactuals using the same rates and yield.
    fine_corner: f64,
    reaming: f64,
}

impl Route {
    pub fn recurring(&self) -> f64 {
        (self.material + self.machine + self.finish) / self.yield_fraction
    }

    pub fn price(&self, qty: f64) -> f64 {
        self.recurring() + self.nre / qty
    }

    fn breakdown(&self, qty: u32) -> ProcessCostBreakdown {
        let q = f64::from(qty);
        let days = (q * self.minutes / (60.0 * self.daily_hours * self.yield_fraction)).ceil();
        ProcessCostBreakdown {
            process: self.process,
            tooling: self.tooling.into(),
            eligible: self.eligible,
            nre_eur: self.nre,
            amortized_nre_eur: self.nre / q,
            material_eur: self.material,
            cycle_minutes: self.minutes,
            machine_eur: self.machine,
            finishing_eur: self.finish,
            yield_fraction: self.yield_fraction,
            scrap_eur: self.recurring() * (1.0 - self.yield_fraction),
            recurring_eur: self.recurring(),
            unit_cost_eur: self.price(q),
            lead_time_days: self.setup_days.saturating_add(days as u32),
        }
    }
}

pub(super) fn routes(g: &PartGeometry, config: &FactoryConfig) -> Result<Vec<Route>, String> {
    use FabProcess::*;
    g.validate()?;
    let vendor = &config.vendor;
    let d = g.bounds.size();
    let (x, y, z) = (f64::from(d.x), f64::from(d.y), f64::from(d.z));
    let stock = (x + 3.0) * (y + 3.0) * (z + 2.0) / 1000.0;
    let v = g.volume_cm3;
    let a = g.surface_area_cm2;
    let bores = f64::from(g.bore_count);
    let material = g.material.to_ascii_lowercase();
    let metal = [
        "alum", "6061", "5052", "steel", "brass", "titanium", "copper", "inox",
    ]
    .iter()
    .any(|m| material.contains(m));
    let sheet = metal && (material.contains("sheet") || x.min(y).min(z) <= 4.0);
    let polymer = !metal && !g.is_pcb;
    let premium = if material.contains("cf") {
        1.6
    } else if material.contains("titanium") {
        3.5
    } else {
        1.0
    };
    let thin_penalty = g.thin_wall_mm.map_or(0.0, |w| (1.2 - w).max(0.0) * 0.06);
    let fine = g
        .min_corner_r_mm
        .map_or(0.0, |r| ((3.0 - r) / 2.0).clamp(0.0, 1.0));
    // Stock removal, finishing passes and hole positioning. R1 needs a small
    // cutter: removing its penalty at R3 saves 35% of milling time.
    let mill = 4.0 + (stock - v).max(0.0) / 11.0 + a * 0.052 + bores * 0.38;
    let extra = mill * fine * (0.35 / 0.65);
    let blank = stock * if metal { 0.044 } else { 0.032 };
    let mut list = Vec::new();
    let mut add = |process,
                   tooling,
                   eligible,
                   setup,
                   material,
                   minutes,
                   rate,
                   finish,
                   good,
                   setup_days: u32| {
        let hourly = vendor
            .hourly_rates_eur
            .get(&process)
            .copied()
            .unwrap_or(rate);
        let cnc = matches!(process, Cnc3Axis | Cnc5Axis);
        let reaming = if cnc { bores * 2.20 } else { 0.0 };
        list.push(Route {
            process,
            tooling,
            eligible,
            nre: setup * vendor.setup_multiplier,
            material: material * premium * vendor.material_multiplier,
            minutes,
            machine: minutes * hourly / 60.0,
            finish: finish + reaming,
            yield_fraction: good - thin_penalty,
            setup_days: setup_days.saturating_add(vendor.transit_days),
            daily_hours: vendor.hours_per_day,
            reaming,
            fine_corner: if cnc { extra * hourly / 60.0 } else { 0.0 },
        });
    };
    // Setup EUR, feedstock EUR, minutes/unit, EUR/hour, finishing EUR, yield, setup days.
    add(
        Fdm,
        "Print bed",
        polymer,
        3.0,
        v * 0.036,
        6.0 + v * 2.1 + z * 0.18,
        8.0,
        2.25 + a * 0.013,
        0.955,
        0,
    );
    add(
        Sla,
        "Resin vat",
        polymer,
        12.0,
        v * 0.15,
        5.0 + z * 0.45 + v * 0.3,
        21.0,
        3.2 + a * 0.018,
        0.94,
        1,
    );
    add(
        Mjf,
        "Nested powder bed",
        polymer,
        36.0,
        v * 0.095,
        1.2 + x * y * z / 30000.0,
        46.0,
        2.65 + a * 0.014,
        0.975,
        2,
    );
    add(
        Cnc3Axis,
        "3-axis fixture",
        !g.is_pcb,
        85.0,
        blank,
        mill + extra,
        72.0,
        1.2 + a * 0.015,
        0.98,
        1,
    );
    add(
        Cnc5Axis,
        "5-axis fixture",
        !g.is_pcb,
        165.0,
        blank,
        mill * 0.68 + extra,
        115.0,
        0.8 + a * 0.009,
        0.985,
        2,
    );
    add(
        SheetMetal,
        "Press brake",
        sheet && !g.is_pcb,
        45.0,
        v * 0.038,
        1.0 + a * 0.007 + bores * 0.06,
        62.0,
        0.65,
        0.975,
        1,
    );
    add(
        Pcba,
        "Stencil and pick-place",
        g.is_pcb,
        120.0,
        a * 0.028,
        0.9 + a * 0.012,
        92.0,
        1.0 + bores * 0.04,
        0.98,
        3,
    );
    // Compare both tool investments at every volume. Switching tooling at a
    // fixed arbitrary quantity would introduce a discontinuity in unit cost.
    let shot = 0.28 + v * 0.006 + a * 0.0007;
    add(
        InjectionMold,
        "P20 prototype",
        polymer,
        2800.0,
        v * 0.006,
        shot,
        64.0,
        0.24,
        0.96,
        14,
    );
    add(
        InjectionMold,
        "H13 four-cavity",
        polymer,
        14500.0,
        v * 0.005,
        shot / 4.0,
        88.0,
        0.11,
        0.99,
        35,
    );
    if list.iter().any(|r| !r.price(1.0).is_finite()) {
        return Err(format!("{} cost exceeds numeric range", g.name));
    }
    Ok(list)
}

pub(super) fn estimate(g: &PartGeometry, routes: &[Route], qty: u32) -> PartCostEstimate {
    let q = f64::from(qty);
    let mut bids: Vec<_> = routes.iter().map(|r| r.breakdown(qty)).collect();
    bids.sort_by(|a, b| {
        a.process
            .cmp(&b.process)
            .then(a.unit_cost_eur.total_cmp(&b.unit_cost_eur))
    });
    bids.dedup_by_key(|r| r.process);
    let best = bids
        .iter()
        .filter(|b| b.eligible)
        .min_by(|a, b| {
            a.unit_cost_eur
                .total_cmp(&b.unit_cost_eur)
                .then(a.recurring_eur.total_cmp(&b.recurring_eur))
        })
        .expect("every valid geometry has a route");
    let mut levers = Vec::new();
    let mut suggest = |process, savings: f64, change: String| {
        if savings >= 0.005 {
            levers.push(DfmCostLever {
                part: g.name.clone(),
                process,
                qty,
                action: format!("{change} (−€{savings:.2}/unit at Qty {qty})"),
                savings_eur_per_unit: savings,
            });
        }
    };
    for r in routes
        .iter()
        .filter(|r| r.eligible && r.process == FabProcess::Cnc3Axis)
    {
        if let Some(radius) = g.min_corner_r_mm
            && r.fine_corner > 0.0
        {
            let percent = 100.0 * r.fine_corner / r.machine;
            suggest(
                r.process,
                r.fine_corner / r.yield_fraction,
                format!(
                    "Widen internal R{radius:.1} to R3.0 mm to cut 3-axis cycle time by {percent:.0}%"
                ),
            );
        }
        if r.reaming > 0.0 {
            suggest(
                r.process,
                r.reaming / r.yield_fraction,
                format!(
                    "If fit allows, relax {} bore(s) from assumed ±0.01 to ±0.05 mm and omit reaming",
                    g.bore_count
                ),
            );
        }
    }
    if best.process == FabProcess::InjectionMold
        && let Some(mjf) = routes.iter().find(|r| r.process == FabProcess::Mjf)
        && let Some(cross) = routes
            .iter()
            .filter(|r| r.process == FabProcess::InjectionMold && r.recurring() < mjf.recurring())
            .map(|r| (r.nre - mjf.nre) / (mjf.recurring() - r.recurring()))
            .min_by(f64::total_cmp)
    {
        suggest(
            best.process,
            mjf.price(q) - best.unit_cost_eur,
            format!(
                "Switch MJF to injection molding after draft review, break-even Qty {:.0}",
                cross.ceil()
            ),
        );
    }
    levers.sort_by(|a, b| b.savings_eur_per_unit.total_cmp(&a.savings_eur_per_unit));
    PartCostEstimate {
        part: g.name.clone(),
        qty,
        best_process: best.process,
        unit_cost_eur: best.unit_cost_eur,
        nre_eur: best.nre_eur,
        lead_time_days: best.lead_time_days,
        processes: bids,
        levers,
    }
}

/// Compare all eight processes, including ineligible reference costs. Setup
/// is amortized once over the requested number of good units.
pub fn estimate_part_cost_all_processes(
    geometry: &PartGeometry,
    qty: u32,
    config: Option<&FactoryConfig>,
) -> Result<PartCostEstimate, String> {
    if qty == 0 {
        return Err("quantity must be positive".into());
    }
    let defaults = FactoryConfig::default();
    let config = config.unwrap_or(&defaults);
    config.validate()?;
    Ok(estimate(geometry, &routes(geometry, config)?, qty))
}
