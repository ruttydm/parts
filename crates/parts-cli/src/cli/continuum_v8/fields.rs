#![forbid(unsafe_code)]
use super::{Assessment, Inputs, ResultOf};
use parts_lang::V8MustRule::*;
use parts_sim::{magneto::*, plasma::*, radiation, wave_optics::*};
use serde_json::json;

impl Inputs<'_> {
    pub fn radiation(&self) -> ResultOf<radiation::RadiationReport> {
        use radiation::{Coating, Orbit, RadiationSpec, TraceSpec, analyze_orbital_radiation};
        let d = self.decl.radiation.as_ref();
        let orbit = self.select("--orbit", d.and_then(|v| v.orbit.as_deref()), "leo_400");
        let coating = self.select(
            "--coating",
            d.and_then(|v| v.coating.as_deref()),
            "white_paint",
        );
        let beta = self
            .args
            .get("--beta-deg")
            .map(|v| {
                v.parse::<f64>()
                    .ok()
                    .filter(|n| (-90.0..=90.0).contains(n))
                    .ok_or("--beta-deg must be in -90..90")
            })
            .transpose()?
            .or(d.and_then(|v| v.beta_deg));
        let mli_layers = self
            .args
            .get("--mli-layers")
            .map(|v| v.parse::<u32>().map_err(|_| "invalid --mli-layers"))
            .transpose()?
            .or(d.and_then(|v| v.mli_layers))
            .unwrap_or(0);
        // Interactive screening resolution. Keep every geometric patch and both
        // eclipse contacts, and report the discretization alongside the result.
        let s = RadiationSpec {
            orbit: match orbit {
                "leo_400" => Orbit::Leo { altitude_km: 400. },
                "geo" => Orbit::Geo,
                "lunar_surface" => Orbit::LunarSurface,
                "deep_space" => Orbit::DeepSpace { rotation_s: 3600. },
                v => return Err(format!("invalid --orbit {v}")),
            },
            hot_beta_deg: beta.unwrap_or(75.),
            cold_beta_deg: beta.unwrap_or(0.),
            coating: match coating {
                "black_anodize" => Coating::BlackAnodize,
                "white_paint" => Coating::WhiteThermalPaint,
                "gold_mli" => Coating::GoldMli,
                "bare_aluminum" => Coating::BareAluminum,
                "solar_cell" => Coating::SolarCellGaAs,
                v => return Err(format!("invalid --coating {v}")),
            },
            mli_layers,
            internal_w: self
                .args
                .number("--internal-w", d.and_then(|v| v.internal_w).unwrap_or(0.))?,
            min_temp_c: d.and_then(|v| v.min_temp_c).unwrap_or(0.),
            max_temp_c: d.and_then(|v| v.max_temp_c).unwrap_or(60.),
            orbits: 1,
            steps_per_orbit: 12,
            trace: TraceSpec {
                rays_per_part: 128,
                sun_samples: 8,
                ..Default::default()
            },
            ..Default::default()
        };
        let r = analyze_orbital_radiation(self.mesh, &s);
        let cycle = |c: &radiation::OrbitalCycle| {
            json!({"period_s":c.period_s,"beta_deg":c.beta_deg,
            "eclipse_fraction":c.eclipse_fraction,"t_min_c":c.t_min_c,"t_max_c":c.t_max_c})
        };
        let valid = r.view_factors.is_some();
        let lo = valid.then_some(r.t_min_c);
        let hi = valid.then_some(r.t_max_c);
        let metrics = json!({"t_min_c":lo,"t_max_c":hi});
        let data = json!({"spec":s,"orbit":orbit,"coating":coating,"t_min_c":lo,"t_max_c":hi,
            "hot":valid.then(||cycle(&r.hot)),"cold":valid.then(||cycle(&r.cold)),"diagnostics":r.diagnostics});
        let mut a = Assessment::new(r, data, metrics);
        for rule in &self.decl.must_rules {
            if let RadTemp { min_c, .. } | RadMin { min_c } = *rule {
                a.require(
                    lo.is_some_and(|x| x >= min_c),
                    radiation::RAD_COLD,
                    format!("must rad_min >= {min_c} C"),
                );
            }
            if let RadTemp { max_c, .. } | RadMax { max_c } = *rule {
                a.require(
                    hi.is_some_and(|x| x <= max_c),
                    radiation::RAD_HOT,
                    format!("must rad_max <= {max_c} C"),
                );
            }
        }
        Ok(a)
    }

    pub fn magneto(&self) -> ResultOf<MagnetoReport> {
        let d = self.decl.magneto.as_ref();
        let core = self.select("--core", d.and_then(|v| v.core.as_deref()), "m19");
        // One electrical cycle per revolution unless the drive frequency is known.
        let rpm = self
            .args
            .number("--rpm", d.and_then(|v| v.rpm).unwrap_or(3000.))?;
        let frequency_hz = self.args.number(
            "--freq-hz",
            if self.args.get("--rpm").is_some() {
                rpm / 60.
            } else {
                d.and_then(|v| v.freq_hz).unwrap_or(rpm / 60.)
            },
        )?;
        let s = MagnetoSpec {
            core: match core {
                "m19" => MagneticMaterial::SiliconSteelM19,
                "steel_1018" => MagneticMaterial::LowCarbonSteel1018,
                "permendur" => MagneticMaterial::Permendur49,
                "ferrite" => MagneticMaterial::FerriteMnZn,
                "air" => MagneticMaterial::Air,
                v => return Err(format!("invalid --core {v}")),
            },
            ampere_turns: self.args.number(
                "--ampere-turns",
                d.and_then(|v| v.ampere_turns).unwrap_or(1000.),
            )?,
            gap_m: self.positive("--air-gap-mm", d.and_then(|v| v.air_gap_mm).unwrap_or(0.4))?
                * 1e-3,
            frequency_hz,
            field_limit_t: d.and_then(|v| v.coil_field_t).unwrap_or(12.),
            ..Default::default()
        };
        let r = analyze_nonlinear_magnetics(self.mesh, &s);
        let valid = r.vertex_risk_01.iter().any(|&v| v >= 0.);
        let peak = valid.then_some(r.peak_b_t);
        let metrics = json!({"peak_b_t":peak,"eddy_power_w":valid.then_some(r.eddy_power_w)});
        let data = json!({"spec":s,"core":core,"rpm":rpm,"model":r.model,"peak_b_t":peak,
            "magnetic_pressure_pa":valid.then_some(r.magnetic_pressure_pa),"hoop_stress_pa":valid.then_some(r.hoop_stress_pa),
            "eddy_power_w":valid.then_some(r.eddy_power_w),"temperature_rise_k":valid.then_some(r.temperature_rise_k),
            "diagnostics":r.diagnostics});
        let mut a = Assessment::new(r, data, metrics);
        for rule in &self.decl.must_rules {
            if let BField { max_t } = *rule {
                a.require(
                    peak.is_some_and(|x| x <= max_t),
                    SATURATION,
                    format!("must b_field <= {max_t} T"),
                );
            }
        }
        Ok(a)
    }

    pub fn wave_optics(&self) -> ResultOf<WaveOpticsReport> {
        use OpticalMaterial as O;
        use WindowMaterial as W;
        let d = self.decl.wave_optics.as_ref();
        let wavelength_m = self.positive(
            "--wavelength-nm",
            d.and_then(|v| v.wavelength_nm).unwrap_or(550.),
        )? * 1e-9;
        // A small fixed stop can sit entirely inside the hole of an annular optic.
        let optic = ["window", "tracker_optic", "diffuser", "lens"]
            .iter()
            .find_map(|&name| self.mesh.parts.iter().find(|p| p.name == name));
        let aperture = optic.map_or(10., |p| {
            let size = p.bounds.size();
            f64::from(size.x.min(size.y))
        });
        let diameter_m = self.positive(
            "--aperture-mm",
            d.and_then(|v| v.aperture_mm).unwrap_or(aperture),
        )? * 1e-3;
        let focal_length_m =
            self.positive("--focal-mm", d.and_then(|v| v.focal_mm).unwrap_or(100.))? * 1e-3;
        let power_w = self
            .args
            .number("--laser-w", d.and_then(|v| v.laser_w).unwrap_or(0.))?;
        let (substrate, material) = match self.select(
            "--substrate",
            d.and_then(|v| v.substrate.as_deref()),
            "fused_silica",
        ) {
            "fused_silica" => (O::FusedSilica, W::FusedSilica),
            "bk7" => (O::BK7, W::BK7),
            "znse" => (O::ZnSe, W::ZnSe),
            "sapphire" => (O::Sapphire, W::Sapphire),
            v => return Err(format!("invalid --substrate {v}")),
        };
        let film = |m| Film::quarter_wave(m, wavelength_m);
        let layers = match self.select("--coating", d.and_then(|v| v.coating.as_deref()), "bare") {
            "bare" => vec![],
            "ar_mgf2" => vec![film(O::MgF2)],
            "bragg_9pair" => [film(O::TiO2), film(O::SiO2)].repeat(9),
            v => return Err(format!("invalid --coating {v}")),
        };
        let s = WaveOpticsSpec {
            pupil: PupilSpec {
                diameter_m,
                wavelength_m,
                focal_length_m,
                ..Default::default()
            },
            coating: Some(Coating {
                incident_index: 1.,
                substrate,
                angle_rad: 0.,
                polarization: Polarization::TE,
                layers,
            }),
            laser: (power_w > 0.).then_some(LaserSpec {
                material,
                power_w,
                absorption_per_m: 0.01,
                waist_m: diameter_m / 5.,
                thickness_m: 0.005,
                window_radius_m: diameter_m / 2.,
            }),
            part_id: optic.map(|p| p.part_id),
            center_mm: None,
        };
        let r = analyze_wave_optics(self.mesh, &s);
        let strehl = r.diffraction.as_ref().map(|p| p.focal_plane.strehl);
        let diffraction = r.diffraction.as_ref().map(|p| {
            json!({
                "strehl": strehl,
                "airy_radius_m": p.focal_plane.airy_radius_m,
                "cutoff_per_m": p.focal_plane.cutoff_per_m,
                "rms_waves": p.rms_waves,
                "marechal_strehl": p.marechal_strehl,
            })
        });
        let metrics = json!({"strehl":strehl,"clear_area_mm2":r.sampled_clear_area_mm2});
        let data = json!({"spec":s,"diffraction":diffraction,"coating":r.coating,"thermal":r.thermal,
            "sampled_clear_area_mm2":r.sampled_clear_area_mm2,"diagnostics":r.diagnostics});
        let mut a = Assessment::new(r, data, metrics);
        for rule in &self.decl.must_rules {
            if let Strehl { min_ratio } = *rule {
                a.require(
                    strehl.is_some_and(|x| x >= min_ratio),
                    DIFFRACTION,
                    format!("must strehl >= {min_ratio}"),
                );
            }
        }
        Ok(a)
    }

    pub fn plasma(&self) -> ResultOf<PlasmaReport> {
        let d = self.decl.plasma.as_ref();
        let default = if self.has("tf_pack") {
            "tokamak"
        } else {
            "ion_thruster"
        };
        let mode = self.select("--mode", d.and_then(|v| v.mode.as_deref()), default);
        let gas = self.select(
            "--propellant",
            d.and_then(|v| v.propellant.as_deref()),
            if mode == "dsmc" { "n2" } else { "xe" },
        );
        let mut s = PlasmaSpec {
            thruster: None,
            tokamak: None,
            flow: None,
        };
        let mut extra = json!({});
        match mode {
            "ion_thruster" => {
                let ion = match gas {
                    "xe" => Ion::Xe,
                    "kr" => Ion::Kr,
                    "ar" => Ion::Ar,
                    v => return Err(format!("unsupported ion {v}, expected xe, kr or ar")),
                };
                let grid =
                    match self.select("--grid", d.and_then(|v| v.grid.as_deref()), "molybdenum") {
                        "molybdenum" => GridMaterial::Molybdenum,
                        "carbon" => GridMaterial::PyrolyticCarbon,
                        v => return Err(format!("invalid --grid {v}")),
                    };
                // The declaration gives the magnitude of the negative grid bias.
                let bias = self
                    .args
                    .get("--accel-v")
                    .map(|v| {
                        v.parse::<f64>()
                            .ok()
                            .filter(|x| x.is_finite())
                            .ok_or("invalid --accel-v")
                    })
                    .transpose()?
                    .or(d.and_then(|v| v.accel_v))
                    .unwrap_or(200.);
                s.thruster = Some(ThrusterSpec {
                    ion,
                    grid,
                    accel_v: -bias.abs(),
                    mission_hours: d.and_then(|v| v.mission_hours).unwrap_or(10000.),
                    ..Default::default()
                });
            }
            "tokamak" => {
                let mut c = ConfinementSpec::default();
                if let Some(b) = self.decl.magneto.as_ref().and_then(|v| v.coil_field_t) {
                    c.field.axis_field_t = b;
                }
                if let Some(ratio) = d.and_then(|v| v.mirror_ratio) {
                    // Independent magnetic mirror comparison, not a tokamak safety factor.
                    extra["mirror_loss_cone_deg"] = json!(ratio.sqrt().recip().asin().to_degrees());
                }
                s.tokamak = Some(c);
            }
            "dsmc" => {
                let gas = match gas {
                    "n2" => Gas::N2,
                    "ar" => Gas::Ar,
                    "xe" => Gas::Xe,
                    v => return Err(format!("unsupported DSMC gas {v}, expected xe, ar or n2")),
                };
                let altitude = self.args.number(
                    "--altitude-km",
                    d.and_then(|v| v.altitude_km).unwrap_or(100.),
                )?;
                if altitude < 90. {
                    return Err("--altitude-km must be >= 90 for the rarefied plate screen".into());
                }
                let mut flow = FlowSpec {
                    gas,
                    ..Default::default()
                };
                flow.density_m3 *= ((100. - altitude) / 50.).exp();
                extra = json!({"altitude_km":altitude,"density_model":"exponential screening estimate, 50 km scale height from 100 km"});
                s.flow = Some(flow);
            }
            v => return Err(format!("invalid --mode {v}")),
        }
        let r = analyze_plasma_and_rarefied(self.mesh, &s);
        let metrics = if let Some(t) = &r.thruster {
            json!({"thrust_n":t.thrust_n,"isp_s":t.isp_s,"sputter_life_h":t.sputter_life_hours})
        } else if let Some(t) = &r.tokamak {
            json!({"contained_fraction":t.contained_fraction,"trapped_fraction":t.trapped_fraction})
        } else if let Some(f) = &r.flow {
            json!({"knudsen":f.knudsen,"heat_w_m2":f.sampled.heat_w_m2})
        } else {
            json!({})
        };
        let data = json!({"spec":s,"mode":mode,"conditions":extra,"thruster":r.thruster,"tokamak":r.tokamak,
            "flow":r.flow,"diagnostics":r.diagnostics});
        let mut a = Assessment::new(r, data, metrics);
        for rule in &self.decl.must_rules {
            if let SputterLife { min_hours } = *rule {
                a.require(
                    a.report
                        .thruster
                        .as_ref()
                        .is_some_and(|t| t.sputter_life_hours.is_none_or(|x| x >= min_hours)),
                    SPUTTER_LIFE,
                    format!("must sputter_life >= {min_hours} h"),
                );
            }
        }
        Ok(a)
    }
}
