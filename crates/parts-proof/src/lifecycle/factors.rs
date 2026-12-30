//! Project screening factors, referenced to ICE v3 / ecoinvent conventions.
//! These are the declared scenario inputs, not extracts from a licensed
//! inventory or supplier-specific environmental product declarations.
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EmissionUnit {
    Kilogram,
    SquareCentimeter,
    KilowattHour,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Material {
    PrimaryAluminum,
    RecycledAluminum,
    SheetAluminum5052,
    StainlessSteel,
    CarbonSteel,
    CopperBrass,
    Titanium,
    Petg,
    Pla,
    AbsAsa,
    Pa12,
    Pa12Cf,
    Tpu,
    Epdm,
    /// PBT-GF30 proxy from Technoform EPD-TIP-GB-20.0, p.12, A1–A3.
    /// <https://www.technoform.com/sites/default/files/2023-05/epd_pbt30_english.pdf#page=12>
    GlassFilledPbt,
    /// Magnet proxy from the comparative SmCo / NdFeB inventory, Table 5.
    /// <https://www.sciencedirect.com/science/article/abs/pii/S0959652620353397>
    NdFeB,
    Fr4Pcb,
    Nmc,
    Lfp,
}

impl Material {
    pub fn unit(self) -> EmissionUnit {
        match self {
            Self::Fr4Pcb => EmissionUnit::SquareCentimeter,
            Self::Nmc | Self::Lfp => EmissionUnit::KilowattHour,
            _ => EmissionUnit::Kilogram,
        }
    }

    /// kg CO2e per declared unit, before stock losses and processing.
    pub fn factor(self) -> f64 {
        match self {
            Self::PrimaryAluminum => 13.1,
            Self::RecycledAluminum => 2.1,
            Self::SheetAluminum5052 => 11.8,
            Self::StainlessSteel => 6.15,
            Self::CarbonSteel => 2.05,
            Self::CopperBrass => 4.1,
            Self::Titanium => 36.,
            Self::Petg => 2.85,
            Self::Pla => 1.80,
            Self::AbsAsa => 3.40,
            Self::Pa12 => 6.90,
            Self::Pa12Cf => 11.5,
            Self::Tpu => 4.2,
            Self::Epdm => 3.1,
            Self::GlassFilledPbt => 3.33,
            Self::NdFeB => 30.,
            Self::Fr4Pcb => 0.065,
            Self::Nmc => 75.,
            Self::Lfp => 55.,
        }
    }

    pub(super) fn aluminum(self) -> bool {
        matches!(
            self,
            Self::PrimaryAluminum | Self::SheetAluminum5052 | Self::RecycledAluminum
        )
    }

    pub(super) fn recognize(raw: &str) -> Option<Self> {
        use Material::*;
        let s = raw.to_ascii_lowercase();
        let any = |names: &[&str]| names.iter().any(|name| s.contains(name));
        let word = |w: &str| {
            s.split(|c: char| !c.is_ascii_alphanumeric())
                .any(|x| x == w)
        };
        Some(if any(&["lfp", "lifepo4"]) {
            Lfp
        } else if any(&["nmc", "ncm"]) {
            Nmc
        } else if any(&["ndfeb", "nd-fe-b", "neodymium"]) {
            NdFeB
        } else if any(&["pbt"]) && any(&["gf", "glass"]) {
            GlassFilledPbt
        } else if any(&["fr4", "fr-4", "pcb"]) {
            Fr4Pcb
        } else if any(&["recycled al", "secondary al"]) {
            RecycledAluminum
        } else if any(&["5052"]) {
            SheetAluminum5052
        } else if word("al") || any(&["6061", "7075", "aluminu", "alumini"]) {
            PrimaryAluminum
        } else if any(&["stainless", "304", "316"]) {
            StainlessSteel
        } else if any(&["steel", "din912/", "skf/"]) {
            CarbonSteel
        } else if any(&["brass", "copper", "ruthex/"]) {
            CopperBrass
        } else if any(&["titanium", "ti-6al", "ti6al"]) {
            Titanium
        } else if any(&["petg", "pet-g"]) {
            Petg
        } else if word("pla") {
            Pla
        } else if word("abs") || word("asa") {
            AbsAsa
        } else if any(&["pa12", "pa-12", "nylon 12"]) {
            if any(&["cf", "carbon"]) { Pa12Cf } else { Pa12 }
        } else if any(&["tpu"]) {
            Tpu
        } else if any(&["epdm"]) {
            Epdm
        } else {
            return None;
        })
    }
}
