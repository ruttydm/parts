//! CNC foam, corrugated blanks, parcel impact screening and pallet estimates.
//! Engineering estimates only. Confirm bearing area, dynamic material response,
//! fold allowances and the full distribution cycle with physical samples.
#![forbid(unsafe_code)]
mod drawing;
pub mod fefco;
pub mod foam;
pub mod ista3a;
pub mod pallet;
mod silhouette;

pub use fefco::{BoxBlank, FefcoStyle, Flute, compile_fefco};
pub use foam::{FoamCradle, export_foam_dxf};
pub use ista3a::{
    DropOrientation, DropResult, DropSpec, FoamCurve, FoamMaterial, PACK_SHOCK, TransitDrop,
    simulate_drop, simulate_ista3a,
};
pub use pallet::{FreightRates, PalletKind, PalletPlan, plan_pallet};

use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PackagingSpec {
    pub material: FoamMaterial,
    pub style: FefcoStyle,
    pub flute: Flute,
    pub fragility_g: f64,
    /// Minimum wall, backing and separate top pad thickness.
    pub cushion_mm: f64,
    pub auto_size: bool,
    /// Defaults to SceneMesh mass.
    pub product_mass_kg: Option<f64>,
    /// Effective flat loaded area. None estimates a 2.4 kPa static bearing
    /// pressure capped by the smallest bounding face. Measure on a prototype.
    pub contact_area_mm2: Option<f64>,
    pub accessory_mm: Option<[f64; 3]>,
    pub accessory_kg: f64,
    pub freight: FreightRates,
}

impl Default for PackagingSpec {
    fn default() -> Self {
        Self {
            material: FoamMaterial::Eva33,
            style: FefcoStyle::F0201,
            flute: Flute::B,
            fragility_g: 40.,
            cushion_mm: 20.,
            auto_size: true,
            product_mass_kg: None,
            contact_area_mm2: None,
            accessory_mm: None,
            accessory_kg: 0.,
            freight: FreightRates::default(),
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct PackagingReport {
    pub product: String,
    pub cradle: Option<FoamCradle>,
    pub foam_dxf: String,
    pub fefco_dxf: String,
    pub box_outer_mm: [f64; 3],
    pub gross_kg: f64,
    pub drops: Vec<TransitDrop>,
    pub recommended_cushion_mm: Option<f64>,
    pub pallets: Vec<PalletPlan>,
    pub diagnostics: Vec<String>,
}

fn recommendation(drops: &[TransitDrop]) -> Option<f64> {
    drops.iter().try_fold(0_f64, |mm, d| {
        Some(mm.max(d.result.recommended_cushion_mm?))
    })
}

fn compile(mesh: &SceneMesh, spec: &PackagingSpec) -> Result<PackagingReport, String> {
    if spec
        .accessory_mm
        .is_some_and(|dims| !dims.iter().all(|v| v.is_finite() && *v > 0.))
        || !spec.accessory_kg.is_finite()
        || spec.accessory_kg < 0.
        || !spec.cushion_mm.is_finite()
        || spec.cushion_mm < 1.
    {
        return Err("#PACK! invalid accessory or cushion".into());
    }
    let proj = silhouette::project(mesh)?;
    let mass = spec
        .product_mass_kg
        .unwrap_or(mesh.total_mass_g as f64 / 1000.);
    let [l, w, h] = proj.size;
    let contact_area_mm2 = spec.contact_area_mm2.unwrap_or_else(|| {
        (mass * 9.80665 * 1e6 / 2400.)
            .min(l * w)
            .min(w * h)
            .min(h * l)
    });
    let mut drop = DropSpec {
        mass_kg: mass,
        height_mm: 910.,
        cushion_mm: spec.cushion_mm,
        contact_area_mm2,
        material: spec.material,
        damping_ns_m: 1.25 * mass,
        fragility_g: spec.fragility_g,
    };
    let mut diagnostics = Vec::new();
    // Start at the specified gauge. Include removed material, a separate
    // top pad, board and accessories in the gross-mass height selection.
    loop {
        let c = drop.cushion_mm;
        let cradle = foam::build(&proj, c, spec.material, spec.accessory_mm)?;
        let [x, y, z] = cradle.stock_mm;
        let carton = compile_fefco([x, y, z + c], spec.style, spec.flute)?;
        let pad_kg = x * y * c * 1e-9 * spec.material.curve().density_kg_m3;
        let board_kg_m2 = match spec.flute {
            Flute::B => 0.55,
            Flute::E => 0.40,
        };
        let gross_kg = mass
            + spec.accessory_kg
            + cradle.mesh.total_mass_g as f64 / 1000.
            + pad_kg
            + carton.area_mm2 * 1e-6 * board_kg_m2;
        let drops = simulate_ista3a(drop, gross_kg)?;
        let recommended_cushion_mm = recommendation(&drops);
        if spec.auto_size
            && let Some(mm) = recommended_cushion_mm
            && mm > c
        {
            drop.cushion_mm = mm;
            continue;
        }
        if drops.iter().any(|d| d.result.diagnostic.is_some()) {
            diagnostics.push(PACK_SHOCK.to_owned());
        }
        let pallets = [PalletKind::Euro, PalletKind::UsGma]
            .into_iter()
            .map(|kind| plan_pallet(kind, carton.outer_mm, gross_kg, spec.freight))
            .collect::<Result<Vec<_>, _>>()?;
        for plan in &pallets {
            if plan.units_per_pallet == 0 {
                diagnostics.push(format!("#PACK! no fit on {:?}", plan.pallet));
            }
        }
        return Ok(PackagingReport {
            foam_dxf: export_foam_dxf(&cradle),
            cradle: Some(cradle),
            fefco_dxf: carton.dxf,
            box_outer_mm: carton.outer_mm,
            gross_kg,
            drops,
            recommended_cushion_mm,
            pallets,
            diagnostics,
            ..Default::default()
        });
    }
}

/// Invalid inputs or failed construction leave the cradle absent with an
/// explicit diagnostic. A built package can still fail the impact screen.
pub fn compile_packaging(doc: &PartDoc, mesh: &SceneMesh, spec: &PackagingSpec) -> PackagingReport {
    let mut report = if !doc.unit_errors.is_empty() || !doc.ref_errors.is_empty() {
        PackagingReport {
            diagnostics: doc
                .unit_errors
                .iter()
                .chain(&doc.ref_errors)
                .cloned()
                .collect(),
            ..Default::default()
        }
    } else {
        compile(mesh, spec).unwrap_or_else(|e| PackagingReport {
            diagnostics: vec![e],
            ..Default::default()
        })
    };
    report.product = doc.title.clone();
    report
}
