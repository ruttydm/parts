use super::{Audit, Code, ComplianceSpec, Severity, material};
use parts_geom::PartKind;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct MaterialDeclaration {
    /// Worst homogeneous-material ppm, in order Pb, Cd, Cr(VI), Hg, PBB,
    /// PBDE, DEHP, BBP, DBP, DIBP. No exemption assumed.
    pub rohs_ppm: Option<[f32; 10]>,
    /// Confirmed grade, colour, thickness and processing condition.
    pub ul94_v0: bool,
    /// Both FDA and EU evidence for the actual formulation and conditions of use.
    pub food_contact_qualified: bool,
}

fn rohs(a: &mut Audit<'_>, name: &str, label: &str, d: &MaterialDeclaration) {
    let substances = [
        "Pb", "Cd", "Cr(VI)", "Hg", "PBB", "PBDE", "DEHP", "BBP", "DBP", "DIBP",
    ];
    let (sev, measured, detail) = if let Some(values) = d.rohs_ppm {
        let over: Vec<_> = values
            .iter()
            .enumerate()
            .filter(|(i, x)| !x.is_finite() || **x < 0. || **x > if *i == 1 { 100. } else { 1000. })
            .map(|(i, x)| format!("{} {x} ppm", substances[i]))
            .collect();
        if over.is_empty() {
            (
                Severity::Pass,
                format!("{values:?} ppm"),
                "Declared concentrations within screening limits.",
            )
        } else {
            (
                Severity::Fail,
                over.join(", "),
                "Replace restricted constituents or document an applicable exemption.",
            )
        }
    } else {
        let lower = label.to_ascii_lowercase();
        let suspect = [
            "lead solder",
            "leaded",
            "snpb",
            "sn63pb",
            "sn60pb",
            "cadmium",
            "cr6+",
            "cr(vi)",
            "hexavalent",
        ]
        .iter()
        .any(|w| lower.contains(w));
        let brass = lower.contains("brass");
        (
            if suspect {
                Severity::Fail
            } else {
                Severity::Warn
            },
            label.to_string(),
            if brass {
                "Brass may contain lead. Obtain the alloy assay and review exemptions."
            } else if suspect {
                "Potential restricted substance. Check solder, plating and homogeneous-material assays."
            } else {
                "Missing supplier concentrations. Request a RoHS declaration."
            },
        )
    };
    a.check(
        Code::Compliance,
        sev,
        name,
        "RoHS",
        measured,
        "Cd ≤100 ppm, other nine ≤1000 ppm each",
        detail,
    );
}

pub(super) fn run(a: &mut Audit<'_>, doc: &PartDoc, s: &ComplianceSpec) {
    let flame = s.require_ul94_v0 || s.mains || s.li_ion;
    if flame {
        for name in &s.enclosures {
            a.part(name);
        }
        if s.enclosures.is_empty() && !a.mesh.parts.iter().any(|p| p.kind == PartKind::Printed) {
            a.unknown(Code::Ref, "enclosure", "Specify enclosure part names");
        }
    }
    if s.require_food_safe {
        for name in &s.food_contact {
            a.part(name);
        }
    }
    let empty = MaterialDeclaration::default();
    for p in &a.mesh.parts {
        let start = a.checks.len();
        let name = &p.name;
        let m = material(doc, p);
        let d = s.declarations.get(name).unwrap_or(&empty);
        if s.require_rohs {
            let mut description = format!("{m} {}", p.label);
            if let Some(item) = doc.bought.iter().find(|item| item.name == *name) {
                description.push_str(&format!(" {} {}", item.sku, item.label));
            }
            rohs(a, name, &description, d);
        }
        if flame
            && (s.enclosures.contains(name)
                || s.enclosures.is_empty() && p.kind == PartKind::Printed)
        {
            let rated = d.ul94_v0
                || m.split(['/', ',', ';']).any(|token| {
                    let grade = token.to_ascii_uppercase().replace([' ', '-'], "");
                    grade == "UL94V0" || grade == "PCFRUL94V0"
                });
            a.check(
                Code::Compliance,
                if rated { Severity::Pass } else { Severity::Fail },
                name,
                "Enclosure flammability",
                format!("{m}, V-0 declared: {rated}"),
                "UL 94 V-0",
                "Verify grade, thickness and process against the listing. FR alone is insufficient.",
            );
        }
        if s.require_food_safe && (s.food_contact.is_empty() || s.food_contact.contains(name)) {
            a.check(
                Code::Compliance,
                if d.food_contact_qualified {
                    Severity::Pass
                } else {
                    Severity::Fail
                },
                name,
                "FDA 21 CFR / EU 1935/2004",
                format!("{m}, qualified: {}", d.food_contact_qualified),
                "Food-contact evidence for intended use",
                "Verify additives, migration, process and cleanability.",
            );
            if p.kind == PartKind::Printed {
                let nozzle = s.nozzle_material.as_deref().unwrap_or("unknown");
                let n = nozzle.to_ascii_lowercase();
                let clean = !n.contains("brass")
                    && ["stainless", "hardened steel", "titanium", "lead-free"]
                        .iter()
                        .any(|x| n.contains(x));
                a.check(
                    Code::Compliance,
                    if clean {
                        Severity::Pass
                    } else {
                        Severity::Fail
                    },
                    name,
                    "Nozzle lead contamination",
                    nozzle,
                    "Dedicated lead-free nozzle",
                    "Avoid brass and qualify a dedicated stainless steel nozzle.",
                );
            }
        }
        if a.checks[start..]
            .iter()
            .any(|c| c.severity != Severity::Pass)
        {
            a.mark(p.part_id, None, 1.);
        }
    }
    if s.require_rohs {
        for item in &doc.bought {
            if !a.mesh.parts.iter().any(|p| p.name == item.name) {
                rohs(
                    a,
                    &item.name,
                    &format!("{} {}", item.sku, item.label),
                    s.declarations.get(&item.name).unwrap_or(&empty),
                );
            }
        }
    }
}
