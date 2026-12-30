//! Orthogonal packing with a fixed upright axis. Search both row directions,
//! including mixed rows of rotated cases. The area bound certifies optimality
//! when met. Non-shelf patterns may improve other results.
#![forbid(unsafe_code)]
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum PalletKind {
    Euro,
    UsGma,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FreightRates {
    pub ocean_eur_per_pallet: f64,
    pub road_eur_per_pallet: f64,
}
impl Default for FreightRates {
    fn default() -> Self {
        Self {
            ocean_eur_per_pallet: 180.,
            road_eur_per_pallet: 95.,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PalletPlan {
    pub pallet: PalletKind,
    pub deck_mm: [f64; 3],
    pub rows_along_y: bool,
    /// Row counts with long and short case edges parallel to each row.
    pub row_counts: [u64; 2],
    pub boxes_per_layer: u64,
    pub area_upper_bound: u64,
    pub layers: u64,
    pub units_per_pallet: u64,
    pub loaded_height_mm: f64,
    /// Share of the 1800 mm envelope above the deck filled by cartons.
    pub utilization_pct: f64,
    pub gross_kg: f64,
    pub ocean_eur_per_unit: Option<f64>,
    pub road_eur_per_unit: Option<f64>,
}

pub fn plan_pallet(
    pallet: PalletKind,
    outer_mm: [f64; 3],
    gross_box_kg: f64,
    rates: FreightRates,
) -> Result<PalletPlan, String> {
    if !outer_mm.iter().all(|v| v.is_finite() && *v >= 1.)
        || !gross_box_kg.is_finite()
        || gross_box_kg <= 0.
        || ![rates.ocean_eur_per_pallet, rates.road_eur_per_pallet]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.)
    {
        return Err("#PACK! invalid carton dimensions, gross mass or freight rates".into());
    }
    let (deck_mm, tare) = match pallet {
        PalletKind::Euro => ([1200., 800., 144.], 25.),
        PalletKind::UsGma => ([1219., 1016., 152.], 22.),
    };
    let [x, y, z] = deck_mm;
    let [a, b, h] = outer_mm;
    let (l, w) = (a.max(b), a.min(b));
    let fit = |extent: f64, size: f64| (extent / size).floor() as u64;
    let mut boxes_per_layer = 0;
    let mut rows_along_y = false;
    let mut row_counts = [0; 2];
    for (run, depth, along_y) in [(x, y, false), (y, x, true)] {
        for n in 0..=fit(depth, w) {
            let m = fit(depth - n as f64 * w, l);
            let count = n * fit(run, l) + m * fit(run, w);
            if count > boxes_per_layer {
                boxes_per_layer = count;
                rows_along_y = along_y;
                row_counts = [n, m];
            }
        }
    }
    // A horizontal or vertical slice of any packing spans a sum of case
    // widths and lengths. Integrate the tightest attainable slice bound.
    let span = |run: f64| {
        (0..=fit(run, w))
            .map(|n| {
                let occupied = n as f64 * w;
                occupied + fit(run - occupied, l) as f64 * l
            })
            .fold(0., f64::max)
    };
    let area_upper_bound = fit((span(x) * y).min(span(y) * x), l * w).max(boxes_per_layer);
    let layers = fit(1800. - z, h);
    let units_per_pallet = boxes_per_layer * layers;
    let units = units_per_pallet as f64;
    let cost = |rate: f64| (units_per_pallet > 0).then(|| rate / units);
    Ok(PalletPlan {
        pallet,
        deck_mm,
        rows_along_y,
        row_counts,
        boxes_per_layer,
        area_upper_bound,
        layers,
        units_per_pallet,
        loaded_height_mm: z + layers as f64 * h,
        utilization_pct: 100. * units * l * w * h / (x * y * (1800. - z)),
        gross_kg: tare + units * gross_box_kg,
        ocean_eur_per_unit: cost(rates.ocean_eur_per_pallet),
        road_eur_per_unit: cost(rates.road_eur_per_pallet),
    })
}
