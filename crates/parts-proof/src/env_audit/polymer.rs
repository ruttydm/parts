use super::{Audit, Code, EnvAuditSpec, Severity};
use parts_geom::PartInstance;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Exposure {
    Ipa,
    Acetone,
    Gasoline,
    EngineOil,
    BrakeFluid,
    GlycolCoolant,
    Saltwater,
    Bleach,
    OutdoorUv,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Polymer {
    Pla,
    Petg,
    Abs,
    Asa,
    Pa6,
    Pa12,
    Pa12Cf,
    Pc,
    Tpu,
    Epdm,
    Fkm,
    Silicone,
}

impl Polymer {
    pub fn parse(material: &str) -> Option<Self> {
        use Polymer::*;
        let m = material.to_ascii_uppercase();
        let words: Vec<_> = m.split(|c: char| !c.is_ascii_alphanumeric()).collect();
        let has = |names: &[&str]| names.iter().any(|name| words.contains(name));
        Some(
            if has(&["PA12CF", "CFPA12"]) || has(&["PA12"]) && has(&["CF", "CARBON"]) {
                Pa12Cf
            } else if has(&["PLA"]) {
                Pla
            } else if has(&["PETG"]) || m.contains("PET-G") {
                Petg
            } else if has(&["ABS"]) {
                Abs
            } else if has(&["ASA"]) {
                Asa
            } else if has(&["PA6"]) || m.contains("NYLON 6") {
                Pa6
            } else if has(&["PA12"]) || m.contains("NYLON 12") {
                Pa12
            } else if has(&["PC", "POLYCARBONATE"]) {
                Pc
            } else if has(&["TPU", "TPU95A"]) {
                Tpu
            } else if has(&["EPDM"]) {
                Epdm
            } else if has(&["FKM", "VITON"]) {
                Fkm
            } else if has(&["SILICONE", "VMQ"]) {
                Silicone
            } else {
                return None;
            },
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Compatibility {
    Resistant,
    Review,
    Incompatible,
}

/// Qualitative room-temperature screen, unstressed stock, dilute aqueous
/// bleach, glycol brake fluid. Review requires grade-specific testing.
/// Outdoor UV assumes no additives or coating beyond the base formulation.
pub fn compatibility(polymer: Polymer, exposure: Exposure) -> Compatibility {
    use Compatibility::{Incompatible as X, Resistant as R, Review as Q};
    use Polymer::*;
    //                  IPA  ketone fuel oil DOT coolant salt bleach UV
    let row = match polymer {
        Pla => [R, Q, X, Q, X, X, Q, X, X],
        Petg => [Q, X, Q, R, Q, Q, R, Q, Q],
        Abs => [Q, X, X, Q, X, Q, R, Q, X],
        Asa => [Q, X, X, Q, X, Q, R, Q, R],
        Pa6 => [R, R, R, R, Q, Q, Q, X, X],
        Pa12 => [R, R, R, R, Q, Q, R, X, Q],
        Pa12Cf => [R, Q, R, R, Q, Q, R, X, Q],
        Pc => [Q, X, X, Q, X, Q, R, Q, Q],
        Tpu => [Q, X, Q, Q, X, Q, Q, X, Q],
        Epdm => [R, R, X, X, R, R, R, R, R],
        Fkm => [R, X, R, R, X, Q, R, R, R],
        Silicone => [R, Q, X, Q, Q, R, R, Q, R],
    };
    row[exposure as usize]
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PolymerVerdict {
    pub part: String,
    pub polymer: Polymer,
    pub exposure: Exposure,
    pub bare_compatibility: Compatibility,
    pub protected: bool,
    pub severity: Severity,
    pub suggestion: String,
}

pub(super) fn evaluate(
    a: &mut Audit<'_>,
    p: &PartInstance,
    poly: Polymer,
    s: &EnvAuditSpec,
    out: &mut Vec<PolymerVerdict>,
) {
    let mut media = s.exposures.clone();
    media.extend(
        s.part_exposures
            .iter()
            .filter(|(name, _)| name == &p.name)
            .map(|(_, e)| *e),
    );
    media.sort_by_key(|e| *e as usize);
    media.dedup();
    for exposure in media {
        let grade = compatibility(poly, exposure);
        let protected = s
            .qualified_barriers
            .iter()
            .any(|(name, e)| name == &p.name && *e == exposure);
        let (severity, risk) = match grade {
            _ if protected => (Severity::Pass, 0.),
            Compatibility::Resistant => (Severity::Pass, 0.),
            Compatibility::Review => (Severity::Warn, 0.5),
            Compatibility::Incompatible => (Severity::Fail, 1.),
        };
        use Exposure::*;
        let suggestion = if protected {
            "Verify continued coverage by the qualified barrier."
        } else if severity == Severity::Pass {
            "Confirm service temperature, time and grade."
        } else {
            match exposure {
                OutdoorUv => "Consider ASA or a qualified UV-stable coating.",
                Ipa | Acetone => {
                    "Consider PA12 or EPDM. Verify solvent concentration and stress cracking."
                }
                Gasoline | EngineOil => "Evaluate fuel-rated PA12 or FKM seals.",
                BrakeFluid | GlycolCoolant | Bleach | Saltwater => {
                    "Evaluate a compatible EPDM grade and retest in the service fluid."
                }
            }
        };
        out.push(PolymerVerdict {
            part: p.name.clone(),
            polymer: poly,
            exposure,
            bare_compatibility: grade,
            protected,
            severity,
            suggestion: suggestion.into(),
        });
        a.mark(p.part_id, None, risk);
        a.check(
            if exposure == OutdoorUv {
                Code::UvDegrade
            } else {
                Code::Chem
            },
            severity,
            &p.name,
            "Polymer exposure",
            format!("{poly:?} / {exposure:?}: {grade:?}"),
            "Resistant grade or qualified barrier",
            suggestion,
        );
    }
}
