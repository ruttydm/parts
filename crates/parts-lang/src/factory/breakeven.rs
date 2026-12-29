//! Batch curves and exact pairwise break-even points, independent of sample spacing.
#![forbid(unsafe_code)]
use super::costing::{Route, estimate, routes};
use super::{DfmCostLever, FabProcess, FactoryConfig, PartCostEstimate, PartGeometry};
use crate::{PartDoc, evaluate_doc_harness, lookup_sku, parse_v4_declarations};
use parts_geom::{PartKind, SceneMesh};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BatchCurvePoint {
    pub qty: u32,
    pub parts: Vec<PartCostEstimate>,
    pub bought_eur: f64,
    pub unit_cost_eur: f64,
    pub batch_cost_eur: f64,
    pub total_nre_eur: f64,
    /// Parallel production, including vendor transit. Excludes assembly labor.
    pub lead_time_days: u32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BreakEvenCrossing {
    pub part: String,
    pub from: FabProcess,
    pub to: FabProcess,
    pub exact_qty: f64,
    /// First whole quantity at which the lower recurring cost pays for setup.
    pub qty: u32,
    pub unit_cost_eur: f64,
    /// False when a third process undercuts both alternatives.
    pub optimal: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct AssemblyFactoryReport {
    pub assembly: String,
    pub region: String,
    pub provider: String,
    pub batch_curve: Vec<BatchCurvePoint>,
    pub break_even_crossings: Vec<BreakEvenCrossing>,
    pub top_levers: Vec<DfmCostLever>,
    pub diagnostics: Vec<String>,
}

fn crossings(part: &str, routes: &[Route]) -> Vec<BreakEvenCrossing> {
    let mut out = Vec::new();
    for a in routes.iter().filter(|r| r.eligible) {
        for b in routes
            .iter()
            .filter(|r| r.eligible && r.process != a.process)
        {
            let saving = a.recurring() - b.recurring();
            if b.nre <= a.nre || saving <= 0.0 {
                continue;
            }
            let q = (b.nre - a.nre) / saving;
            if !(1.0..=f64::from(u32::MAX)).contains(&q) {
                continue;
            }
            let cost = a.price(q);
            // Within a process only its cheapest tooling option counts.
            let cheaper = |r: &Route| r.eligible && r.price(q) < cost * (1.0 - 1e-12);
            if routes
                .iter()
                .filter(|r| cheaper(r))
                .any(|r| r.process == a.process || r.process == b.process)
            {
                continue;
            }
            out.push(BreakEvenCrossing {
                part: part.into(),
                from: a.process,
                to: b.process,
                exact_qty: q,
                qty: q.ceil() as u32,
                unit_cost_eur: cost,
                optimal: !routes.iter().any(cheaper),
            });
        }
    }
    out
}

/// Explicit quantities override config, which overrides a source factory block.
/// Unpriced hardware is listed in diagnostics and excluded from the subtotal.
/// Empty curves indicate invalid inputs. All assembly costs are per finished
/// assembly unless explicitly marked batch or NRE.
pub fn compile_factory_economics(
    doc: &PartDoc,
    mesh: &SceneMesh,
    quantities: &[u32],
    config: Option<&FactoryConfig>,
) -> AssemblyFactoryReport {
    let mut report = AssemblyFactoryReport {
        assembly: doc.title.clone(),
        ..Default::default()
    };
    let mut defaults = FactoryConfig::default();
    if config.is_none() {
        let v4 = parse_v4_declarations(&doc.source);
        report.diagnostics.extend(v4.errors);
        if let Some(factory) = v4.factory {
            if let Some(q) = factory.quantities {
                defaults.quantities = q;
            }
            if let Some(provider) = factory.provider {
                defaults.provider = provider;
            }
            if let Some(region) = factory.region {
                defaults.region = region;
            }
        }
    }
    let config = config.unwrap_or(&defaults);
    report.region.clone_from(&config.region);
    report.provider.clone_from(&config.provider);
    if let Err(e) = config.validate() {
        report.diagnostics.push(e);
        return report;
    }
    let quantities = if quantities.is_empty() {
        &config.quantities
    } else {
        quantities
    };
    if quantities.contains(&0) {
        report.diagnostics.push("quantity must be positive".into());
        return report;
    }
    // A buy declaration covers its instances, including any not drawn in the
    // scene. Imported hardware with no declaration is counted from the mesh.
    let mut bought = 0.0;
    let mut covered = BTreeMap::new();
    for item in &doc.bought {
        let price = config
            .diymapper_sku_eur
            .get(&item.sku)
            .copied()
            .unwrap_or(item.unit_cost_eur.into());
        bought += price * f64::from(item.qty);
        *covered.entry(item.sku.as_str()).or_insert(0_u64) += u64::from(item.qty);
    }
    let harness = evaluate_doc_harness(doc, mesh);
    if let Some(h) = &harness {
        bought += f64::from(h.total_cost_eur);
        if !h.all_ok {
            report
                .diagnostics
                .push("#APPROX! review wire routing before ordering".into());
        }
    }
    let mut parts = Vec::new();
    for part in &mesh.parts {
        let g = PartGeometry::from_mesh(part, mesh);
        if let PartKind::Bought { sku } = &part.kind {
            if let Some(left) = covered.get_mut(sku.as_str())
                && *left > 0
            {
                *left -= 1;
                continue;
            }
            if harness.is_some() && sku.starts_with("WIRE-AWG") {
                continue;
            }
            if !g.is_pcb {
                if let Some(price) = config
                    .diymapper_sku_eur
                    .get(sku)
                    .copied()
                    .or_else(|| lookup_sku(sku).map(|p| f64::from(p.unit_cost_eur)))
                {
                    bought += price;
                } else {
                    report
                        .diagnostics
                        .push(format!("#APPROX! missing price for {} ({sku})", part.name));
                }
                continue;
            }
        }
        let bids = match routes(&g, config) {
            Ok(routes) => routes,
            Err(e) => {
                report.diagnostics.push(e);
                return report;
            }
        };
        report
            .break_even_crossings
            .extend(crossings(&part.name, &bids));
        parts.push((g, bids));
    }
    if parts.is_empty() && mesh.parts.is_empty() && doc.bought.is_empty() && harness.is_none() {
        report
            .diagnostics
            .push("#REF! no assembly components".into());
        return report;
    }
    report
        .break_even_crossings
        .sort_by(|a, b| a.exact_qty.total_cmp(&b.exact_qty));
    for &qty in quantities {
        let estimates: Vec<_> = parts
            .iter()
            .map(|(g, bids)| estimate(g, bids, qty))
            .collect();
        let unit_cost_eur = bought + estimates.iter().map(|e| e.unit_cost_eur).sum::<f64>();
        for e in &estimates {
            report.top_levers.extend(e.levers.iter().cloned());
        }
        report.batch_curve.push(BatchCurvePoint {
            qty,
            bought_eur: bought,
            unit_cost_eur,
            batch_cost_eur: unit_cost_eur * f64::from(qty),
            total_nre_eur: estimates.iter().map(|e| e.nre_eur).sum(),
            lead_time_days: estimates
                .iter()
                .map(|e| e.lead_time_days)
                .max()
                .unwrap_or(config.vendor.transit_days),
            parts: estimates,
        });
    }
    report
        .top_levers
        .sort_by(|a, b| b.savings_eur_per_unit.total_cmp(&a.savings_eur_per_unit));
    // Repeated geometry changes have identical savings across the curve.
    let mut seen = BTreeSet::new();
    report.top_levers.retain(|lever| {
        seen.insert((
            lever.part.clone(),
            lever.process,
            lever.savings_eur_per_unit.to_bits(),
        ))
    });
    report.top_levers.truncate(10);
    report
}
