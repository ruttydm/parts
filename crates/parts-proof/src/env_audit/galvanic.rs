use super::{Audit, Code, EnvAuditSpec, Severity};
use parts_geom::PartInstance;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Environment {
    Marine,
    OutdoorHumid,
    #[default]
    Indoor,
}

impl Environment {
    pub fn limit_v(self) -> f64 {
        match self {
            Self::Marine => 0.15,
            Self::OutdoorHumid => 0.25,
            Self::Indoor => 0.50,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Conductor {
    Magnesium,
    Zinc,
    Aluminum,
    CarbonSteel,
    Stainless,
    Brass,
    Bronze,
    Copper,
    Titanium,
    Graphite,
}

impl Conductor {
    pub fn parse(material: &str) -> Option<Self> {
        use Conductor::*;
        let m = material.to_ascii_lowercase();
        let words: Vec<_> = m.split(|c: char| !c.is_ascii_alphanumeric()).collect();
        let has = |names: &[&str]| names.iter().any(|name| words.contains(name));
        Some(
            if has(&["graphite", "cfrp", "cf", "carbonfiber", "carbonfibre"])
                || m.contains("carbon fiber")
                || m.contains("carbon fibre")
            {
                Graphite
            } else if has(&["mg", "magnesium", "az31", "az91"]) {
                Magnesium
            } else if has(&["zinc", "zn", "galvanized", "galvanised"]) {
                Zinc
            } else if has(&[
                "6061",
                "7075",
                "5052",
                "al6061",
                "al7075",
                "al5052",
                "aluminum",
                "aluminium",
                "al",
            ]) {
                Aluminum
            } else if has(&[
                "stainless",
                "inox",
                "304",
                "316",
                "316l",
                "304l",
                "ss304",
                "ss316",
                "ss316l",
                "a2",
                "a4",
            ]) {
                Stainless
            } else if has(&["steel", "mildsteel", "carbonsteel", "fe"]) {
                CarbonSteel
            } else if has(&["brass"]) {
                Brass
            } else if has(&["bronze"]) {
                Bronze
            } else if has(&["copper", "cu"]) {
                Copper
            } else if has(&["titanium", "ti", "ti6al4v"]) {
                Titanium
            } else {
                return None;
            },
        )
    }

    /// Project reference series (V vs SCE). ASTM G82 describes how to develop
    /// a series for an electrolyte, not a universal table of service potentials.
    pub fn potential_v(self) -> f64 {
        match self {
            Self::Magnesium => -1.75,
            Self::Zinc => -1.20,
            Self::Aluminum => -0.90,
            Self::CarbonSteel => -0.85,
            Self::Stainless => -0.50,
            Self::Brass | Self::Bronze => -0.40,
            Self::Copper => -0.35,
            Self::Titanium => -0.15,
            Self::Graphite => 0.25,
        }
    }
}

pub fn anodic_index_v(material: &str) -> Option<f64> {
    Conductor::parse(material).map(Conductor::potential_v)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GalvanicPair {
    pub anode: String,
    pub cathode: String,
    pub anode_area_mm2: f64,
    pub cathode_area_mm2: f64,
    pub area_ratio: f64,
    pub delta_v: f64,
    pub limit_v: f64,
    /// None for a bolted connection outside the proximity band.
    pub gap_mm: Option<f32>,
    pub bolted: bool,
    pub isolated: bool,
    pub severity: Severity,
    /// ΔE/limit × sqrt(max(1, area ratio)), before any electrical isolation.
    pub area_weighted_score: f64,
    pub risk_01: f32,
}

fn listed(pairs: &[(String, String)], a: &str, b: &str) -> bool {
    pairs
        .iter()
        .any(|(x, y)| x == a && y == b || x == b && y == a)
}

pub(super) fn evaluate(
    a: &mut Audit<'_>,
    parts: &[(&PartInstance, Conductor)],
    s: &EnvAuditSpec,
    out: &mut Vec<GalvanicPair>,
) {
    let limit = s.environment.limit_v();
    for (i, &one) in parts.iter().enumerate() {
        for &two in &parts[..i] {
            if one.1 == two.1 {
                continue;
            }
            let ((an, metal), (cat, noble)) = if one.1.potential_v() < two.1.potential_v() {
                (one, two)
            } else {
                (two, one)
            };
            let bolted = listed(&s.bolted, &an.name, &cat.name);
            let low = &a.bodies[&an.part_id];
            let high = &a.bodies[&cat.part_id];
            let gap = low.gap(high, 0.601);
            let gap_mm = (gap <= 0.600_001).then_some(gap);
            if gap_mm.is_none() && !bolted {
                continue;
            }
            let isolated = listed(&s.isolated, &an.name, &cat.name)
                || metal == Conductor::Aluminum && s.anodized.contains(&an.name)
                || noble == Conductor::Aluminum && s.anodized.contains(&cat.name);
            let delta = noble.potential_v() - metal.potential_v();
            let ratio = high.area / low.area;
            // Design heuristic: never discount excessive potential. A larger
            // cathode raises the risk score and can independently trigger review.
            let score = delta / limit * ratio.max(1.).sqrt();
            let severity = if isolated {
                Severity::Pass
            } else if delta > limit + 1e-10 {
                Severity::Fail
            } else if score > 1. + 1e-10 {
                Severity::Warn
            } else {
                Severity::Pass
            };
            let risk = if isolated {
                0.
            } else {
                (score / 2.).min(1.) as f32
            };
            out.push(GalvanicPair {
                anode: an.name.clone(),
                cathode: cat.name.clone(),
                anode_area_mm2: low.area,
                cathode_area_mm2: high.area,
                area_ratio: ratio,
                delta_v: delta,
                limit_v: limit,
                gap_mm,
                bolted,
                isolated,
                severity,
                area_weighted_score: score,
                risk_01: risk,
            });
            a.mark(an.part_id, None, risk);
            a.mark(cat.part_id, None, risk);
            let detail = if isolated {
                "Declared isolation. Verify insulation survives fastening and wear."
            } else if severity == Severity::Pass {
                "Within the selected screening limits."
            } else {
                concat!(
                    "Fit a nylon washer and sleeve or verify sealed anodizing. ",
                    "Recheck any Ti fastener against the mating alloy. ",
                    "Anti-seize alone is not electrical isolation."
                )
            };
            a.check(
                Code::Galvanic,
                severity,
                &an.name,
                "Galvanic couple",
                format!(
                    "{} → {}: ΔE={delta:.3} V, cathode/anode={ratio:.3}, score={score:.3}",
                    an.name, cat.name
                ),
                format!(
                    "{:?} ≤ {limit:.2} V, area-weighted score ≤ 1",
                    s.environment
                ),
                detail,
            );
        }
    }
}
