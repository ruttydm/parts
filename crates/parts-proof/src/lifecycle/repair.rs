//! Repairability screening. This is a transparent engineering proxy for
//! disassembly criteria, not an official product-category certification.
use super::{Item, diagnostic, graph, inventory};
use crate::{CheckItem, DiagnosticCode};
use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Attachment {
    StandardMetricScrew,
    CaptiveThumbscrew,
    SnapClip,
    PressFitBearing,
    AdhesiveGlue,
    HeatSetInsert,
    Magnet,
    Lift,
}

impl Attachment {
    pub fn seconds(self) -> u64 {
        match self {
            Self::StandardMetricScrew => 8,
            Self::CaptiveThumbscrew => 4,
            Self::SnapClip => 5,
            Self::PressFitBearing => 25,
            Self::AdhesiveGlue => 90,
            Self::HeatSetInsert => 30,
            Self::Magnet => 3,
            Self::Lift => 5,
        }
    }

    fn tool(self, item: &Item<'_>) -> Option<String> {
        Some(
            match self {
                Self::StandardMetricScrew => {
                    let text = format!(
                        "{} {}",
                        item.sku.unwrap_or_default().to_ascii_lowercase(),
                        item.description()
                    );
                    let size = text.split(['/', ' ', '_', '-']).find_map(|s| {
                        let s = s.strip_prefix('m')?;
                        let n = s.trim_end_matches(|c: char| !c.is_ascii_digit());
                        n.split(['x', '×']).next()?.parse::<f32>().ok()
                    });
                    match size {
                        Some(2.) => "Hex 1.5 mm",
                        Some(2.5) => "Hex 2.0 mm",
                        Some(3.) => "Hex 2.5 mm",
                        Some(4.) => "Hex 3.0 mm",
                        Some(5.) => "Hex 4.0 mm",
                        Some(6.) => "Hex 5.0 mm",
                        Some(8.) => "Hex 6.0 mm",
                        Some(10.) => "Hex 8.0 mm",
                        Some(12.) => "Hex 10.0 mm",
                        _ => "Hex (verify size)",
                    }
                }
                Self::PressFitBearing => "Bearing puller",
                Self::AdhesiveGlue => "Heat gun",
                Self::HeatSetInsert => "Soldering iron",
                _ => return None,
            }
            .into(),
        )
    }

    fn is_screw(self) -> bool {
        matches!(self, Self::StandardMetricScrew | Self::CaptiveThumbscrew)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct RepairSpec {
    /// Part names, buy aliases or SKUs. Empty selects all wear items.
    pub targets: Vec<String>,
    pub min_score: f64,
    pub fixed_parts: Vec<String>,
    /// Override the removal operation, e.g. a bonded cover.
    pub attachments: BTreeMap<String, Attachment>,
    /// Fastener name, alias or SKU -> retained part.
    pub fastens: BTreeMap<String, String>,
}

impl Default for RepairSpec {
    fn default() -> Self {
        Self {
            targets: Vec::new(),
            min_score: 6.,
            fixed_parts: Vec::new(),
            attachments: BTreeMap::new(),
            fastens: BTreeMap::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TeardownStep {
    pub part: String,
    pub qty: u32,
    pub attachment: Attachment,
    pub direction: Option<graph::Direction>,
    pub prerequisites: Vec<String>,
    pub tool: Option<String>,
    pub seconds: u64,
    pub destructive: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SparePart {
    pub part: String,
    pub sku: Option<String>,
    pub qty: u64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RepairReport {
    pub targets: Vec<String>,
    pub paths: Vec<graph::ExtractionPath>,
    pub steps: Vec<TeardownStep>,
    pub total_screws: u64,
    pub tools: Vec<String>,
    pub total_seconds: u64,
    /// Longest chain of access barriers, excluding the target and its hardware.
    pub disassembly_depth: usize,
    pub score: f64,
    pub passed: bool,
    pub diagnostics: Vec<CheckItem>,
    pub spare_parts: Vec<SparePart>,
    pub assumptions: Vec<String>,
}

fn has(text: &str, terms: &[&str]) -> bool {
    terms.iter().any(|t| text.contains(t))
}

fn classify(item: &Item<'_>) -> (Attachment, bool) {
    use Attachment::*;
    let text = item.description();
    let word = |terms: &[&str]| {
        text.split(|c: char| !c.is_ascii_alphanumeric())
            .any(|w| terms.contains(&w))
    };
    let support = word(&[
        "cover", "lid", "panel", "mount", "housing", "bracket", "seat", "bore", "holder", "block",
        "tray", "guard", "socket", "case",
    ]);
    let bearing = text.contains("skf/") || (!support && text.contains("bearing"));
    let wear = bearing
        || (!support
            && (has(
                &text,
                &[
                    "battery", "batt_", "li-ion", "cell", "gasket", "pcb", "fr-4", "fr4",
                ],
            ) || word(&["fan", "fans", "gears", "gear", "pinion"])));
    let kind = if has(
        &text,
        &["thumbscrew", "thumb screw", "thumb_screw", "thumb-screw"],
    ) {
        CaptiveThumbscrew
    } else if has(&text, &["din912/", "bolt", "screw", "shcs"]) {
        StandardMetricScrew
    } else if has(&text, &["ruthex/", "heat-set", "heat_set", "heat set"]) {
        HeatSetInsert
    } else if bearing {
        PressFitBearing
    } else if has(&text, &["adhesive", "glue", "epoxy"]) {
        AdhesiveGlue
    } else if has(&text, &["snap", "clip"]) {
        SnapClip
    } else if word(&["magnet", "magnets", "neodymium"]) || text.contains("kj/") {
        Magnet
    } else {
        Lift
    };
    (kind, wear)
}

fn override_for<'a, T>(map: &'a BTreeMap<String, T>, item: &Item<'_>) -> Option<&'a T> {
    map.get(&item.name)
        .or_else(|| item.purchase.and_then(|b| map.get(&b.name)))
        .or_else(|| item.sku.and_then(|sku| map.get(sku)))
}

fn build_owner<'a>(doc: &'a PartDoc, item: &Item<'_>) -> Option<&'a str> {
    doc.source.lines().find_map(|line| {
        let mut words = line.split_whitespace();
        words.find(|&word| word == "fasten")?;
        if !item.matches(words.next()?) || words.next()? != "into" {
            return None;
        }
        words.next()?.split('.').next()
    })
}

fn is_cover(item: &Item<'_>) -> bool {
    has(
        &item.name.to_ascii_lowercase(),
        &["cover", "lid", "panel", "door", "shell", "barrier"],
    )
}

fn locks(
    doc: &PartDoc,
    items: &[Item<'_>],
    kinds: &[Attachment],
    spec: &RepairSpec,
    report: &mut RepairReport,
) -> Vec<BTreeSet<usize>> {
    let mut locks = vec![BTreeSet::new(); items.len()];
    for (i, item) in items.iter().enumerate() {
        let owner = override_for(&spec.fastens, item)
            .map(String::as_str)
            .or_else(|| build_owner(doc, item));
        // A bonded panel is itself the barrier. A separate adhesive purchase,
        // like a screw, must be released before its host moves.
        let hardware = item.sku.is_some() || kinds[i].is_screw() || !is_cover(item);
        if owner.is_none()
            && (!hardware || matches!(kinds[i], Attachment::Lift | Attachment::PressFitBearing))
        {
            continue;
        }
        let mut found = false;
        for (j, host) in items.iter().enumerate() {
            if i == j {
                continue;
            }
            let held = if let Some(key) = owner {
                host.matches(key)
            } else if kinds[j] != Attachment::Lift && !is_cover(host) {
                false
            } else if let (Some(p), Some(q)) = (item.part, host.part) {
                // Allow small head clearance at a seated fastener.
                let mut bounds = p.bounds;
                let gap = parts_geom::Vec3::new(0.25, 0.25, 0.25);
                bounds.min = bounds.min.sub(gap);
                bounds.max = bounds.max.add(gap);
                bounds.intersects(&q.bounds)
            } else {
                item.part.is_none() && is_cover(host)
            };
            if held {
                locks[j].insert(i);
                found = true;
            }
        }
        if owner.is_none() && item.part.is_none() && found {
            report
                .assumptions
                .push(format!("Unplaced {} retains all covers", item.name));
        }
        if !found && (item.part.is_none() || owner.is_some()) {
            report.diagnostics.push(diagnostic(
                DiagnosticCode::Ref,
                format!("Unresolved attachment for {}", item.name),
            ));
        }
    }
    locks
}

fn score(report: &RepairReport) -> f64 {
    // 30% depth, 20% hardware standardness, 20% tools, 30% intact access.
    let depth = (3. - 0.6 * report.disassembly_depth as f64).max(0.);
    let tools = (2. - 0.5 * report.tools.len() as f64).max(0.);
    let penalty = report
        .steps
        .iter()
        .map(|s| match s.attachment {
            Attachment::AdhesiveGlue => 2.,
            Attachment::HeatSetInsert | Attachment::PressFitBearing => 1.,
            Attachment::SnapClip => 0.5,
            _ => 0.,
        })
        .fold(0., f64::max);
    let intact = if report.steps.iter().any(|s| s.destructive) {
        0.
    } else {
        3.
    };
    (depth + (2. - penalty) + tools + intact).clamp(0., 10.)
}

pub fn analyze_repairability(doc: &PartDoc, mesh: &SceneMesh, spec: &RepairSpec) -> RepairReport {
    let items = inventory(doc, mesh);
    let mut report = RepairReport::default();
    let mut targets = BTreeSet::new();
    let mut kit = BTreeMap::new();
    let mut kinds = Vec::new();
    for key in spec
        .targets
        .iter()
        .chain(&spec.fixed_parts)
        .chain(spec.attachments.keys())
        .chain(spec.fastens.keys())
        .chain(spec.fastens.values())
    {
        if !items.iter().any(|item| item.matches(key)) {
            report.diagnostics.push(diagnostic(
                DiagnosticCode::Ref,
                format!("Unknown part {key}"),
            ));
        }
    }
    for (i, item) in items.iter().enumerate() {
        let (kind, wear) = classify(item);
        let kind = override_for(&spec.attachments, item)
            .copied()
            .unwrap_or(kind);
        kinds.push(kind);
        let selected = if spec.targets.is_empty() {
            wear
        } else {
            spec.targets.iter().any(|key| item.matches(key))
        };
        if selected {
            targets.insert(i);
            report.targets.push(item.name.clone());
        }
        if wear || selected || !matches!(kind, Attachment::Lift | Attachment::AdhesiveGlue) {
            let key = item.sku.unwrap_or(&item.name);
            let spare = kit.entry(key).or_insert_with(|| SparePart {
                part: item.name.clone(),
                sku: item.sku.map(String::from),
                qty: 0,
            });
            spare.qty += u64::from(item.qty);
        }
        if item.part.is_some_and(|p| {
            !p.bounds.is_valid() || p.bounds.size().to_array().iter().any(|x| !x.is_finite())
        }) {
            report.diagnostics.push(diagnostic(
                DiagnosticCode::Solid,
                format!("Invalid bounds for {}", item.name),
            ));
        }
        if selected && item.part.is_none() {
            report.diagnostics.push(diagnostic(
                DiagnosticCode::Ref,
                format!("Missing placement for {}", item.name),
            ));
        }
    }
    report.spare_parts = kit.into_values().collect();
    if targets.is_empty() {
        report.diagnostics.push(diagnostic(
            DiagnosticCode::Ref,
            "No repair target identified".into(),
        ));
    }
    if !(0.0..=10.).contains(&spec.min_score) {
        report.diagnostics.push(diagnostic(
            DiagnosticCode::Unit,
            "Repair threshold must be in 0..10".into(),
        ));
    }
    let locks = locks(doc, &items, &kinds, spec, &mut report);
    let triangles = graph::triangles(mesh);
    let nodes: Vec<_> = items
        .iter()
        .enumerate()
        .map(|(i, item)| graph::Node {
            routes: graph::routes(&items, i, &triangles, &locks, &mut report.paths),
            seconds: kinds[i].seconds() * u64::from(item.qty),
            fixed: spec.fixed_parts.iter().any(|key| item.matches(key)),
        })
        .collect();
    if !report.diagnostics.is_empty() {
        return report;
    }
    let plan = match graph::shortest(&nodes, targets.clone()) {
        Ok(plan) => plan,
        Err(reason) => {
            report
                .diagnostics
                .push(diagnostic(DiagnosticCode::Retain, reason.into()));
            return report;
        }
    };
    let mut tools = BTreeSet::new();
    let mut depth = vec![0; items.len()];
    for (i, r) in plan {
        let item = &items[i];
        let route = &nodes[i].routes[r];
        let kind = kinds[i];
        let tool = kind.tool(item);
        tools.extend(tool.iter().cloned());
        if kind.is_screw() {
            report.total_screws += u64::from(item.qty);
        }
        report.total_seconds += nodes[i].seconds;
        let prior = route.required.iter().map(|&j| depth[j]).max().unwrap_or(0);
        if targets.contains(&i) {
            report.disassembly_depth = report.disassembly_depth.max(prior);
        }
        let barrier = matches!(kind, Attachment::Lift | Attachment::PressFitBearing)
            || (item.sku.is_none() && !kind.is_screw() && is_cover(item));
        depth[i] = prior + usize::from(barrier);
        report.steps.push(TeardownStep {
            part: item.name.clone(),
            qty: item.qty,
            attachment: kind,
            direction: route.direction,
            prerequisites: route
                .required
                .iter()
                .map(|&j| items[j].name.clone())
                .collect(),
            tool,
            seconds: nodes[i].seconds,
            destructive: kind == Attachment::AdhesiveGlue,
        });
    }
    report.tools = tools.into_iter().collect();
    report.score = score(&report);
    report.passed = report.score >= spec.min_score;
    if !report.passed {
        let mut d = diagnostic(
            DiagnosticCode::RepairScore,
            "Estimated repairability below threshold".into(),
        );
        d.measured = format!("{:.2}/10", report.score);
        d.limit = format!(">= {:.2}/10", spec.min_score);
        report.diagnostics.push(d);
    }
    report
}
