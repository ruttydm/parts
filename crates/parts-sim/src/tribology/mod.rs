#![forbid(unsafe_code)]
//! P15.3 — Tribology screening. SI unless a field suffix says otherwise.
//! One representative contact per detected family. Material properties,
//! mating geometry and duty come from the spec, not mesh tessellation.
//! Default ratings and lubricant data are examples, not certification.

mod film;
mod gear;
mod hertz;
mod life;

pub use film::*;
pub use gear::*;
pub use hertz::*;
pub use life::*;

use parts_geom::{PartKind, SceneMesh};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub const SCUFF: &str = "#SCUFF!";
pub const PITTING: &str = "#PITTING!";
pub const WEAR_LIFE: &str = "#WEAR_LIFE!";

fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TribologySpec {
    pub film: FilmSpec,
    pub thermal: [Thermal; 2],
    pub wear: WearSpec,
    pub target_hours: f64,
    pub gear: GearSpec,
    pub bearing: BearingSpec,
    /// Relative race/element curvature. None selects an illustrative ball
    /// or roller contact based on the bearing kind.
    pub bearing_geometry: Option<ContactGeometry>,
    pub bearing_solids: [Elastic; 2],
    /// Local normal force divided by the equivalent bearing load.
    pub element_load_fraction: f64,
    /// None selects by CAD metadata. Some(empty) disables this family.
    pub gear_part_ids: Option<Vec<u32>>,
    pub bearing_part_ids: Option<Vec<u32>>,
}

impl Default for TribologySpec {
    fn default() -> Self {
        Self {
            film: FilmSpec::default(),
            thermal: [Thermal::STEEL; 2],
            wear: WearSpec::default(),
            target_hours: 1000.,
            gear: GearSpec::default(),
            bearing: BearingSpec::default(),
            bearing_geometry: None,
            bearing_solids: [Elastic::STEEL; 2],
            element_load_fraction: 0.6,
            gear_part_ids: None,
            bearing_part_ids: None,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ContactReport {
    pub hertz: HertzReport,
    pub film: FilmReport,
    pub flash: FlashReport,
    pub wear: WearReport,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Diagnostic {
    pub code: String,
    pub message: String,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct TribologyReport {
    pub gear: Option<GearReport>,
    pub bearing: Option<BearingReport>,
    pub gear_contact: Option<ContactReport>,
    pub bearing_contact: Option<ContactReport>,
    pub diagnostics: Vec<Diagnostic>,
    /// Maximum normalized utilization per selected surface, -1 elsewhere.
    pub vertex_risk_01: Vec<f32>,
}

impl TribologyReport {
    fn flag(&mut self, code: &str, message: impl Into<String>) {
        self.diagnostics.push(Diagnostic {
            code: code.into(),
            message: message.into(),
        });
    }

    fn contact(
        &mut self,
        group: &str,
        input: HertzSpec,
        s: &TribologySpec,
    ) -> Result<(ContactReport, f64), &'static str> {
        let hertz = hertz_contact(&input)?;
        let film = ehl_film(&hertz, &s.film)?;
        let [v1, v2] = s.film.speeds_m_s;
        // Width-averaged line load for an elliptical patch.
        let flash = blok_flash(
            input.load_n / (2. * hertz.a_m),
            hertz.b_m,
            [v1, v2],
            s.thermal,
            film.mu,
            s.film.bulk_c,
            film.oil.scuff_limit_c,
        )?;
        let wear = archard_wear(&s.wear, hertz.mean_pressure_pa, v1 - v2, s.target_hours)?;
        if flash.scuff {
            self.flag(
                SCUFF,
                format!(
                    "{group}: {:.2} C exceeds {:.2} C",
                    flash.contact_c, flash.scuff_limit_c
                ),
            );
        }
        if wear.failed {
            self.flag(
                WEAR_LIFE,
                format!(
                    "{group}: {:.3} um wear exceeds {:.3} um",
                    wear.depth_m * 1e6,
                    s.wear.allowable_depth_m * 1e6
                ),
            );
        }
        let margin = flash.scuff_limit_c - s.film.bulk_c;
        let thermal = if margin <= 0. {
            1.
        } else {
            flash.rise_k / margin
        };
        Ok((
            ContactReport {
                hertz,
                film,
                flash,
                wear,
            },
            thermal.max(wear.utilization),
        ))
    }

    fn gear_rating(&mut self, s: &TribologySpec) -> Result<f64, &'static str> {
        let gear = agma_2001(&s.gear)?;
        self.gear = Some(gear);
        if gear.pitting {
            self.flag(
                PITTING,
                format!("Gear contact safety {:.3} below 1.1", gear.s_h),
            );
        }
        if gear.s_f < 1. {
            self.flag(
                "#BEND!",
                format!("Gear root safety {:.3} below 1", gear.s_f),
            );
        }
        let (contact, risk) = self.contact("Gear", gear.hertz_input, s)?;
        self.gear_contact = Some(contact);
        Ok(risk.max(1.1 / gear.s_h).max(1. / gear.s_f))
    }

    fn bearing_rating(&mut self, s: &TribologySpec) -> Result<f64, &'static str> {
        let oil = s.film.lubricant.properties(s.film.bulk_c)?;
        let life = iso281_life(&s.bearing, oil.kinematic_cst, s.target_hours)?;
        self.bearing = Some(life);
        if life.failed {
            let reason = match life.modified_hours {
                Some(h) => format!(
                    "Bearing basic or modified life below target (minimum {:.1} h)",
                    h.min(life.l10h)
                ),
                None => "Bearing kappa below 0.1, cannot establish modified ISO 281 life".into(),
            };
            self.flag(WEAR_LIFE, reason);
        }
        let geometry = s.bearing_geometry.unwrap_or(match s.bearing.kind {
            BearingKind::Ball => ContactGeometry::Point {
                rx_m: 0.0016,
                ry_m: 0.025,
            },
            BearingKind::Roller => ContactGeometry::Line {
                radius_m: 0.002,
                length_m: 0.006,
            },
        });
        let input = HertzSpec {
            geometry,
            load_n: s.bearing.equivalent_load_n * s.element_load_fraction,
            solids: s.bearing_solids,
        };
        let (contact, risk) = self.contact("Bearing", input, s)?;
        self.bearing_contact = Some(contact);
        Ok(risk
            .max(s.target_hours / life.l10h)
            .max(life.modified_hours.map_or(1., |h| s.target_hours / h)))
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Family {
    Gear,
    Bearing,
}

fn selected(
    mesh: &SceneMesh,
    family: Family,
    ids: &Option<Vec<u32>>,
    out: &mut TribologyReport,
) -> BTreeSet<u32> {
    if let Some(selected) = ids {
        let mut valid = BTreeSet::new();
        for id in selected {
            if mesh.parts.iter().any(|p| p.part_id == *id) {
                valid.insert(*id);
            } else {
                out.flag("#REF!", format!("Unknown contact part {id}"));
            }
        }
        return valid;
    }
    let mut matched = BTreeSet::new();
    for p in &mesh.parts {
        let name = p.name.to_ascii_lowercase();
        let active = match family {
            Family::Gear => {
                let mut tokens = name.split(|c: char| !c.is_ascii_alphanumeric());
                tokens.any(|t| matches!(t, "gear" | "pinion" | "planet" | "sun"))
                    || name == "drive_knob"
            }
            Family::Bearing => {
                let sku_match = matches!(&p.kind, PartKind::Bought { sku }
                    if sku.contains("608-2rs") || sku.contains("61804-2rs"));
                sku_match
                    || name == "bearing"
                    || name.starts_with("bearing_6")
                    || name.ends_with("_race")
            }
        };
        if active {
            matched.insert(p.part_id);
        }
    }
    matched
}

fn project(
    mesh: &SceneMesh,
    parts: &BTreeSet<u32>,
    family: Family,
    risk: f64,
    out: &mut TribologyReport,
) {
    let mut surfaces = BTreeMap::<u32, BTreeSet<u32>>::new();
    for f in &mesh.faces {
        if !parts.contains(&f.part_id) {
            continue;
        }
        let path = f.path.to_ascii_lowercase();
        let active = match family {
            Family::Gear => path.contains(".teeth") || path.contains(".flank"),
            Family::Bearing => path.contains("inner_race") || path.contains("outer_race"),
        };
        if active {
            surfaces.entry(f.part_id).or_default().insert(f.face_id);
        }
    }
    let mut found = BTreeSet::new();
    for (v, value) in mesh.vertices.iter().zip(&mut out.vertex_risk_01) {
        if parts.contains(&v.part_id)
            && surfaces
                .get(&v.part_id)
                .is_none_or(|faces| faces.contains(&v.face_id))
        {
            found.insert(v.part_id);
            *value = value.max(risk.clamp(0., 1.) as f32);
        }
    }
    for id in parts.difference(&found) {
        out.flag("#REF!", format!("No contact vertices for part {id}"));
    }
}

/// Project onto named tooth/race faces, or the selected part if the CAD
/// representation lacks named contact surfaces. Unknowns never pass silently.
pub fn analyze_tribology(mesh: &SceneMesh, spec: &TribologySpec) -> TribologyReport {
    let mut out = TribologyReport {
        vertex_risk_01: vec![-1.; mesh.vertices.len()],
        ..Default::default()
    };
    let gears = selected(mesh, Family::Gear, &spec.gear_part_ids, &mut out);
    let bearings = selected(mesh, Family::Bearing, &spec.bearing_part_ids, &mut out);
    if gears.is_empty() && bearings.is_empty() {
        out.flag("#REF!", "No gear or bearing contact selected");
    }
    for (family, ids) in [(Family::Gear, gears), (Family::Bearing, bearings)] {
        if ids.is_empty() {
            continue;
        }
        let result = match family {
            Family::Gear => out.gear_rating(spec),
            Family::Bearing => out.bearing_rating(spec),
        };
        match result {
            Ok(risk) => project(mesh, &ids, family, risk, &mut out),
            Err(message) => out.flag("#APPROX!", message),
        }
    }
    out
}
