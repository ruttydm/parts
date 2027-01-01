#![forbid(unsafe_code)]
use super::{Assessment, Inputs, ResultOf};
use parts_lang::V8MustRule::*;
use parts_sim::{dem::*, stability::*, tribology::*, vibro::*};
use serde_json::json;

impl Inputs<'_> {
    pub fn stability(&self) -> ResultOf<StabilityReport> {
        let d = self.decl.stability.as_ref();
        let bc = match self.select("--bc", d.and_then(|v| v.bc.as_deref()), "pinned_pinned") {
            "pinned_pinned" => BoundaryCondition::PinnedPinned,
            "fixed_free" => BoundaryCondition::FixedFree,
            "fixed_pinned" => BoundaryCondition::FixedPinned,
            "fixed_fixed" => BoundaryCondition::FixedFixed,
            v => return Err(format!("invalid --bc {v}")),
        };
        let balance_grade = match self.select(
            "--balance",
            d.and_then(|v| v.balance_grade.as_deref()),
            "G2.5",
        ) {
            "G1.0" => BalanceGrade::G1_0,
            "G2.5" => BalanceGrade::G2_5,
            "G6.3" => BalanceGrade::G6_3,
            v => return Err(format!("invalid --balance {v}")),
        };
        let rpm = if self.has("rotor_top") { 4200. } else { 0. };
        let spec = StabilitySpec {
            bc,
            balance_grade,
            axial_load_n: self
                .positive("--load-n", d.and_then(|v| v.axial_load_n).unwrap_or(1000.))?,
            shell_knockdown: d.and_then(|v| v.shell_knockdown).unwrap_or(true),
            rpm: self
                .args
                .number("--rpm", d.and_then(|v| v.rpm).unwrap_or(rpm))?,
            min_separation_pct: d.and_then(|v| v.min_separation_pct).unwrap_or(15.),
            ..Default::default()
        };
        let r = analyze_stability(self.mesh, &spec);
        let data = json!({"spec":spec,"members":r.members,"lambda_min":r.lambda_min,"buckle_sf":r.buckle_sf,
            "safety_margin":r.safety_margin,"whirl_margin_pct":r.whirl_margin_pct,"rotor":r.rotor,
            "rotor_model":r.rotor_model,"shaft_part_id":r.shaft_part_id,"disk_part_id":r.disk_part_id,
            "diagnostics":r.diagnostics});
        let metrics = json!({"buckle_sf":r.buckle_sf,"whirl_margin_pct":r.whirl_margin_pct});
        let mut a = Assessment::new(r, data, metrics);
        for rule in &self.decl.must_rules {
            match *rule {
                BuckleSf { min_sf } => a.require(
                    a.report.buckle_sf.is_some_and(|x| x >= min_sf),
                    BUCKLE,
                    format!("must buckle_sf >= {min_sf}"),
                ),
                WhirlMargin { min_pct } => a.require(
                    a.report.whirl_margin_pct.is_some_and(|x| x >= min_pct),
                    WHIRL,
                    format!("must whirl_margin >= {min_pct} %"),
                ),
                _ => {}
            }
        }
        Ok(a)
    }

    pub fn dem(&self) -> ResultOf<DemReport> {
        let d = self.decl.dem.as_ref();
        let soil = self.select(
            "--soil",
            d.and_then(|v| v.soil.as_deref()),
            if self.has("tread") {
                "lunar_regolith"
            } else {
                "dry_sand"
            },
        );
        let preset = match soil {
            "lunar_regolith" => SoilPreset::LunarRegolithSimulant,
            "dry_sand" => SoilPreset::DryQuartzSand,
            "loose_clay" => SoilPreset::LooseClay,
            "wet_loam" => SoilPreset::WetLoam,
            v => return Err(format!("invalid --soil {v}")),
        };
        let g = if soil == "lunar_regolith" {
            1.62
        } else {
            9.80665
        };
        let gravity_m_s2 =
            self.positive("--gravity", d.and_then(|v| v.gravity_m_s2).unwrap_or(g))?;
        let wheel = WheelSpec {
            soil: preset.parameters(),
            gravity_m_s2,
            load_n: self.positive("--load-n", d.and_then(|v| v.wheel_load_n).unwrap_or(8.))?,
            slip_ratio: self
                .args
                .number("--slip", d.and_then(|v| v.slip_ratio).unwrap_or(0.45))?,
            ..Default::default()
        };
        if wheel.slip_ratio > 1. {
            return Err("--slip must be in 0..1".into());
        }
        let outlet = d.and_then(|v| v.hopper_orifice_mm);
        let grain = d.and_then(|v| v.particle_dia_mm);
        let hopper = (outlet.is_some() || grain.is_some() || self.has("hopper")).then(|| {
            let default = HopperSpec::default();
            HopperSpec {
                gravity_m_s2,
                bulk_density_kg_m3: wheel.soil.bulk_density_kg_m3,
                outlet_mm: outlet.unwrap_or(default.outlet_mm),
                grain_mm: grain.unwrap_or(default.grain_mm),
                ..default
            }
        });
        let spec = DemSpec {
            wheel,
            hopper,
            use_spec_dimensions: outlet.is_some(),
            ..Default::default()
        };
        let r = analyze_granular_terramechanics(self.mesh, &spec);
        let data = json!({"spec":spec,"soil":soil,"part_name":r.part_name,"wheel":r.wheel,"hopper":r.hopper,"diagnostics":r.diagnostics});
        let ratio = r.wheel.as_ref().map(|w| w.sinkage_ratio);
        let metrics = if let Some(h) = &r.hopper {
            json!({"flow_kg_s":h.beverloo_kg_s,"discharged":h.discharged})
        } else {
            json!({"sinkage_ratio":ratio,"drawbar_pull_n":r.wheel.as_ref().map(|w|w.drawbar_pull_n)})
        };
        let mut a = Assessment::new(r, data, metrics);
        for rule in &self.decl.must_rules {
            if let SinkageRatio { max_ratio } = *rule {
                a.require(
                    ratio.is_some_and(|x| x <= max_ratio),
                    SINKAGE,
                    format!("must sinkage_ratio <= {max_ratio}"),
                );
            }
        }
        Ok(a)
    }

    pub fn tribology(&self) -> ResultOf<TribologyReport> {
        let d = self.decl.tribology.as_ref();
        let mut s = TribologySpec::default();
        let oil = self.select(
            "--lubricant",
            d.and_then(|v| v.lubricant.as_deref()),
            "iso_vg68",
        );
        s.film.lubricant = match oil {
            "iso_vg32" => Lubricant::IsoVg32,
            "iso_vg68" => Lubricant::IsoVg68,
            "iso_vg220" => Lubricant::IsoVg220,
            "pao46" => Lubricant::SyntheticPao46,
            "dry" => Lubricant::DryUnlubricated,
            v => return Err(format!("invalid --lubricant {v}")),
        };
        if let Some(rq) = d.and_then(|v| v.roughness_um) {
            s.film.rq_m = [rq * 1e-6; 2];
        }
        if let Some(module) = d.and_then(|v| v.gear_module_mm) {
            s.gear.module_m = module * 1e-3;
        }
        if let Some(teeth) = d.and_then(|v| v.teeth) {
            s.gear.pinion_teeth = teeth;
        }
        if self.args.get("--load-n").is_some() || d.and_then(|v| v.load_n).is_some() {
            let load = self.positive(
                "--load-n",
                d.and_then(|v| v.load_n)
                    .unwrap_or(s.bearing.equivalent_load_n),
            )?;
            s.bearing.equivalent_load_n = load;
            s.gear.tangential_load_n = load;
        }
        s.target_hours = self.positive(
            "--hours",
            d.and_then(|v| v.target_hours).unwrap_or(s.target_hours),
        )?;
        let rpm = self
            .args
            .number("--rpm", d.and_then(|v| v.rpm).unwrap_or(s.bearing.rpm))?;
        // Preserve the model's nominal slide/roll ratio as shaft speed changes.
        s.film.speeds_m_s = s.film.speeds_m_s.map(|v| v * rpm / s.bearing.rpm);
        s.bearing.rpm = rpm;
        let r = analyze_tribology(self.mesh, &s);
        let lambda = [&r.gear_contact, &r.bearing_contact]
            .into_iter()
            .flatten()
            .map(|c| c.film.lambda)
            .reduce(f64::min);
        let life = r.bearing.as_ref().map(|b| b.l10h);
        let data = json!({"spec":s,"lubricant":oil,"gear":r.gear,"bearing":r.bearing,"gear_contact":r.gear_contact,
            "bearing_contact":r.bearing_contact,"diagnostics":r.diagnostics});
        let metrics =
            json!({"ehl_lambda":lambda,"l10_h":life,"gear_sf":r.gear.as_ref().map(|g|g.s_h)});
        let mut a = Assessment::new(r, data, metrics);
        for rule in &self.decl.must_rules {
            match *rule {
                EhlLambda { min_lambda } => a.require(
                    lambda.is_some_and(|x| x >= min_lambda),
                    SCUFF,
                    format!("must ehl_lambda >= {min_lambda}"),
                ),
                BearingLife { min_hours } => a.require(
                    life.is_some_and(|x| x >= min_hours),
                    WEAR_LIFE,
                    format!("must bearing_life >= {min_hours} h"),
                ),
                _ => {}
            }
        }
        Ok(a)
    }

    pub fn vibro(&self) -> ResultOf<VibroReport> {
        let d = self.decl.vibro.as_ref();
        let profile = self.select(
            "--profile",
            d.and_then(|v| v.profile.as_deref()),
            "nasa_gevs",
        );
        let mut s = VibroSpec {
            profile: match profile {
                "nasa_gevs" => PsdProfile::NasaGevs,
                "falcon9" => PsdProfile::Falcon9Payload,
                "mil810h_truck" => PsdProfile::MilStd810HTruck,
                v => return Err(format!("invalid --profile {v}")),
            },
            modal_q: self.positive("--q", d.and_then(|v| v.q_factor).unwrap_or(10.))?,
            pulse: ShockPulse::HalfSine {
                peak_g: self.positive("--srs-g", d.and_then(|v| v.srs_peak_g).unwrap_or(10.))?,
                duration_s: d.and_then(|v| v.srs_pulse_ms).unwrap_or(11.) * 1e-3,
            },
            ..Default::default()
        };
        s.srs.q = s.modal_q;
        s.fatigue.duration_s = self.positive(
            "--duration-s",
            d.and_then(|v| v.duration_s).unwrap_or(s.fatigue.duration_s),
        )?;
        if let Some(material) = d.and_then(|v| v.material.as_deref()) {
            let m = material.to_ascii_uppercase();
            (s.young_mpa, s.density_g_cm3) = if m.contains("STEEL") {
                (200000., 7.85)
            } else if m.contains("TI6AL4V") || m.contains("TITANIUM") {
                (114000., 4.43)
            } else if [
                "6061", "ALUMIN", "PLA", "PETG", "ASA", "ABS", "PA12", "NYLON",
            ]
            .iter()
            .any(|k| m.contains(k))
            {
                let p = parts_sim::fea::FilamentKind::from_material_str(material).props();
                (p.e_xy_mpa, f64::from(p.density_g_cm3))
            } else {
                return Err(format!("unsupported vibro material {material}"));
            };
        }
        let r = analyze_vibro_qualification(self.mesh, &s);
        let damage = r
            .psd
            .as_ref()
            .map(|p| p.fatigue.dirlik_damage.max(p.fatigue.steinberg_damage));
        let data = json!({"spec":s,"profile":profile,"mass_kg":r.mass_kg,"modes":r.modes,"psd":r.psd,
            "srs":r.srs,"sound":r.sound,"diagnostics":r.diagnostics});
        let metrics = json!({"rms_g":r.psd.as_ref().map(|p|p.response_rms_g),"damage":damage});
        let mut a = Assessment::new(r, data, metrics);
        for rule in &self.decl.must_rules {
            if let VibeDamage { max_damage } = *rule {
                a.require(
                    damage.is_some_and(|x| x <= max_damage),
                    VIBE_PSD,
                    format!("must vibe_damage <= {max_damage}"),
                );
            }
        }
        Ok(a)
    }
}
