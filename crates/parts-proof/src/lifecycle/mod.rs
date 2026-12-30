//! Disassembly planning and cradle-to-gate screening estimates (P13.8).
#![forbid(unsafe_code)]

mod factors;
mod graph;
mod lca;
mod repair;

pub use factors::{EmissionUnit, Material};
pub use graph::{Direction, ExtractionPath};
pub use lca::{
    FreightLeg, FreightMode, Grid, LcaPartInput, LcaPartRow, LcaReport, LcaSpec, Process,
    analyze_carbon_lca,
};
pub use repair::{
    Attachment, RepairReport, RepairSpec, SparePart, TeardownStep, analyze_repairability,
};

use crate::{CheckItem, DiagnosticCode, EvidenceKind, Severity};
use parts_geom::{PartInstance, PartKind, SceneMesh};
use parts_lang::{BoughtSku, PartDoc};

/// Each placed part is one unit. Only the balance of a purchase line can
/// contribute additional units. Keep the alias for build steps and overrides.
struct Item<'a> {
    name: String,
    sku: Option<&'a str>,
    purchase: Option<&'a BoughtSku>,
    part: Option<&'a PartInstance>,
    qty: u32,
}

impl Item<'_> {
    fn matches(&self, key: &str) -> bool {
        self.name == key || self.sku == Some(key) || self.purchase.is_some_and(|p| p.name == key)
    }

    fn description(&self) -> String {
        format!(
            "{} {} {} {}",
            self.name,
            self.sku.unwrap_or_default(),
            self.purchase.map_or("", |b| &b.label),
            self.part.map_or("", |p| &p.label),
        )
        .to_ascii_lowercase()
    }
}

fn inventory<'a>(doc: &'a PartDoc, mesh: &'a SceneMesh) -> Vec<Item<'a>> {
    let mut remaining: Vec<_> = doc.bought.iter().map(|b| b.qty).collect();
    let mut items = Vec::new();
    for p in &mesh.parts {
        let sku = match &p.kind {
            PartKind::Bought { sku } => Some(sku.as_str()),
            PartKind::Printed => None,
        };
        let purchase = doc
            .bought
            .iter()
            .enumerate()
            .filter(|(i, b)| {
                remaining[*i] > 0
                    && (sku.is_some_and(|s| s.eq_ignore_ascii_case(&b.sku))
                        || (sku.is_none() && p.name == b.name))
            })
            .min_by_key(|(_, b)| p.name != b.name)
            .map(|(i, b)| {
                remaining[i] -= 1;
                b
            });
        items.push(Item {
            name: p.name.clone(),
            sku: sku.or_else(|| purchase.map(|b| b.sku.as_str())),
            purchase,
            part: Some(p),
            qty: 1,
        });
    }
    for (b, qty) in doc.bought.iter().zip(remaining) {
        if qty == 0 {
            continue;
        }
        let mut name = b.name.clone();
        if items.iter().any(|i| i.name == name) {
            name = format!("{}[unplaced]", b.name);
        }
        items.push(Item {
            name,
            sku: Some(&b.sku),
            purchase: Some(b),
            part: None,
            qty,
        });
    }
    items
}

fn diagnostic(code: DiagnosticCode, detail: String) -> CheckItem {
    CheckItem {
        code,
        severity: Severity::Fail,
        title: "Lifecycle analysis".into(),
        face: None,
        detail,
        measured: String::new(),
        limit: String::new(),
        evidence: EvidenceKind::Estimated,
        calibration: "Screening estimate".into(),
    }
}
