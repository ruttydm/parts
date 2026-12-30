#![forbid(unsafe_code)]
//! Manufacturing, teardown and carbon scenarios.
use super::{Assessment, Inputs, ResultOf};
use parts_fab::{metal_fab::*, packaging::*};
use parts_geom::Vec3;
use parts_lang::V7MustRule::*;
use parts_proof::{env_audit::Conductor, lifecycle::*};
use serde_json::json;

impl Inputs<'_> {
    pub fn pack(&self) -> ResultOf<PackagingReport> {
        let d = self.decl.pack.as_ref();
        let style = match self.select(
            "--box",
            d.and_then(|v| v.box_style.as_deref()),
            "fefco_0201",
        ) {
            "fefco_0201" => FefcoStyle::F0201,
            "fefco_0427" => FefcoStyle::F0427,
            k => return Err(format!("unknown --box {k}")),
        };
        let flute = match self.select("--flute", d.and_then(|v| v.flute.as_deref()), "B") {
            "B" => Flute::B,
            "E" => Flute::E,
            k => return Err(format!("unknown --flute {k}")),
        };
        let foam = self.select("--foam", d.and_then(|v| v.foam.as_deref()), "eva_30");
        let (material, assumption) = match foam {
            "eva_30" => (
                FoamMaterial::Eva33,
                "EVA 30 uses the 33 kg/m³ reference curve",
            ),
            "eva_45" => (FoamMaterial::Eva45, "EVA 45 kg/m³ reference curve"),
            "pu_25" => (
                FoamMaterial::PuOpenCell,
                "PU 25 uses the 24 kg/m³ open-cell curve",
            ),
            k => return Err(format!("unknown --foam {k}")),
        };
        let pallet = match self.select("--pallet", d.and_then(|v| v.pallet.as_deref()), "euro") {
            "euro" => PalletKind::Euro,
            "us_gma" => PalletKind::UsGma,
            k => return Err(format!("unknown --pallet {k}")),
        };
        let mut limit = d.and_then(|v| v.max_shock_g);
        for rule in &self.decl.must_rules {
            if let PackShock { max_g } = *rule {
                limit = Some(limit.unwrap_or(max_g).min(max_g));
            }
        }
        let mut s = PackagingSpec {
            material,
            style,
            flute,
            ..Default::default()
        };
        if let Some(max) = limit {
            s.fragility_g = max;
        }
        // A fixed contact pressure overloads stiff EVA and underloads PU.
        // Leave 20% force margin at the plateau, within the smallest face.
        let mut sides = self.mesh.bounds.size().to_array();
        sides.sort_by(f32::total_cmp);
        let weight = f64::from(self.mesh.total_mass_g) * 0.00980665;
        s.contact_area_mm2 = Some(
            (0.8 * s.fragility_g * weight * 1e6 / material.curve().plateau_pa)
                .min(f64::from(sides[0] * sides[1])),
        );
        let custom =
            self.args.get("--drop-mm").is_some() || d.is_some_and(|v| v.drop_height_mm.is_some());
        let mut r = if custom {
            let height = self.args.number(
                "--drop-mm",
                d.and_then(|v| v.drop_height_mm).unwrap_or_default(),
            )?;
            if height <= 0. {
                return Err("--drop-mm must be positive".into());
            }
            // The engine sizes for the standard mass-dependent drop. For
            // another height replay all ten orientations and rebuild the
            // blank and cradle at the worst required cushion thickness.
            s.auto_size = false;
            let mut r = custom_drop(self, &s, height)?;
            if let Some(mm) = r.recommended_cushion_mm
                && mm > s.cushion_mm
            {
                s.cushion_mm = mm;
                r = custom_drop(self, &s, height)?;
            }
            r
        } else {
            compile_packaging(self.doc, self.mesh, &s)
        };
        r.pallets.retain(|p| p.pallet == pallet);
        let peak = r.drops.iter().map(|d| d.result.peak_g).fold(0., f64::max);
        let summary = format!("{style:?} · {:.3} kg gross · {peak:.1} g peak", r.gross_kg);
        let data = json!({"spec":s,"assumption":assumption,"foam":foam,"pallet":pallet,"box_outer_mm":r.box_outer_mm,"gross_kg":r.gross_kg,
        "drop_mm":r.drops.first().map(|d|d.result.input.height_mm),"peak_g":peak,"drops":r.drops,"recommended_cushion_mm":r.recommended_cushion_mm,
        "cushion_mm":r.cradle.as_ref().map(|c|c.cushion_mm),"pallets":r.pallets,"diagnostics":r.diagnostics});
        Ok(Assessment::new(r, summary, data))
    }

    pub fn metal(&self) -> ResultOf<MetalFabReport> {
        let d = self.decl.metal_fab.as_ref();
        let process = self.select("--process", d.and_then(|v| v.process.as_deref()), "casting");
        let alloy = self
            .select("--alloy", d.and_then(|v| v.alloy.as_deref()), "")
            .to_ascii_lowercase()
            .replace(['-', ' ', '_'], "");
        let mut warp = d.and_then(|v| v.max_warp_mm);
        for rule in &self.decl.must_rules {
            if let WeldWarp { max_mm } = *rule {
                warp = Some(warp.unwrap_or(max_mm).min(max_mm));
            }
        }
        // Casting a union of assembled components would invent connected
        // sections. Keep original vertex IDs for projection onto the assembly.
        let p = self
            .mesh
            .parts
            .iter()
            .max_by(|a, b| {
                Conductor::parse(&a.material)
                    .is_some()
                    .cmp(&Conductor::parse(&b.material).is_some())
                    .then(a.volume_mm3.total_cmp(&b.volume_mm3))
            })
            .ok_or("metal-fab needs a solid")?;
        let mut mesh = self.mesh.clone();
        mesh.parts = vec![p.clone()];
        mesh.faces.retain(|f| f.part_id == p.part_id);
        mesh.indices = self
            .mesh
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .filter(|t| mesh.vertices[t[0] as usize].part_id == p.part_id)
            .flatten()
            .copied()
            .collect();
        mesh.bounds = p.bounds;
        mesh.watertight = p.watertight;
        let size = p.bounds.size();
        let mut s = MetalFabSpec {
            voxel_mm: (size.len() / 350.).max(0.5),
            casting: None,
            welding: None,
            lpbf: None,
        };
        let invalid = || format!("unsupported --alloy {alloy} for {process}");
        match process {
            "casting" => {
                s.casting = Some(CastingSpec {
                    alloy: match alloy.as_str() {
                        "" | "a356" | "aluminum" => CastingAlloy::A356,
                        "grayiron" | "greyiron" => CastingAlloy::GrayIron,
                        "316l" | "cast316l" => CastingAlloy::Cast316L,
                        "bronze" => CastingAlloy::Bronze,
                        _ => return Err(invalid()),
                    },
                    ..Default::default()
                })
            }
            "lpbf" => {
                s.lpbf = Some(LpbfSpec {
                    alloy: match alloy.as_str() {
                        "" | "ti6al4v" => LpbfAlloy::Ti6Al4V,
                        "inconel718" | "in718" => LpbfAlloy::Inconel718,
                        "alsi10mg" => LpbfAlloy::AlSi10Mg,
                        "316l" | "stainless316l" => LpbfAlloy::Stainless316L,
                        _ => return Err(invalid()),
                    },
                    ..Default::default()
                })
            }
            "welding" => {
                let alloy = match alloy.as_str() {
                    "" | "al6061t6" | "6061t6" | "6061" | "al6061" => WeldAlloy::Al6061T6,
                    "304" | "stainless304" => WeldAlloy::Stainless304,
                    "mildsteel" | "steel" => WeldAlloy::MildSteel,
                    "ti6al4v" => WeldAlloy::Ti6Al4V,
                    _ => return Err(invalid()),
                };
                let center = p.bounds.center();
                let start_mm = Vec3::new(p.bounds.min.x, center.y, p.bounds.max.z);
                let mut end_mm = start_mm;
                end_mm.x = p.bounds.max.x;
                s.welding = Some(WeldingSpec {
                    alloy,
                    thickness_mm: size.z.into(),
                    width_mm: size.y.into(),
                    length_mm: size.x.into(),
                    tolerance_mm: warp.unwrap_or(1.).max(f64::EPSILON),
                    sequence: WeldSequence::Sequential,
                    beads: vec![WeldBead {
                        start_mm,
                        end_mm,
                        side: WeldSide::Positive,
                        process: WeldProcess::Tig,
                        volts: 12.,
                        amps: 100.,
                        travel_mm_s: 5.,
                    }],
                });
            }
            k => return Err(format!("unknown --process {k}")),
        }
        let mut r = analyze_metal_fab(self.doc, &mesh, &s);
        for (v, risk) in mesh.vertices.iter().zip(&mut r.vertex_risk_01) {
            if v.part_id != p.part_id
                || (r.casting.is_none() && r.welding.is_none() && r.lpbf.is_none())
            {
                *risk = -1.;
            }
        }
        let summary = format!("{process} · {} · {} findings", p.name, r.diagnostics.len());
        let data = json!({"spec":s,"process":process,"part":p.name,"casting":r.casting,"welding":r.welding,"lpbf":r.lpbf,"diagnostics":r.diagnostics,
        "assumption":"Largest conductive body, or largest body as an alloy candidate. Welding uses a reference longitudinal TIG bead on the bounding plate."});
        let mut a = Assessment::new(r, summary, data);
        if let (Some(min), Some(c)) = (d.and_then(|v| v.riser_modulus_ratio), &a.report.casting)
            && c.hotspots
                .iter()
                .any(|h| h.riser.modulus_mm < h.modulus_mm * min)
        {
            a.issue(
                "#HOTSPOT!",
                format!("Suggested riser below {min}× section modulus"),
            );
        }
        if let (Some(min), Some(_)) = (d.and_then(|v| v.min_powder_hole_mm), &a.report.lpbf)
            && min > 3.
        {
            a.issue(
                "#POWDER_TRAP!",
                format!("Fixed 3 mm powder gauge cannot verify {min} mm"),
            );
        }
        Ok(a)
    }

    pub fn repair(&self) -> ResultOf<RepairReport> {
        let d = self.decl.repair.as_ref();
        let mut s = RepairSpec::default();
        if let Some(name) = self
            .args
            .get("--target-part")
            .or_else(|| d.and_then(|v| v.target_part.as_deref()))
            // Prefer a placed, serviceable pack over unplaced BOM hardware
            // whose label happens to contain the word "battery".
            .or_else(|| {
                self.mesh
                    .parts
                    .iter()
                    .find(|p| matches!(p.name.as_str(), "li_ion_pack" | "battery_pack"))
                    .map(|p| p.name.as_str())
            })
        {
            s.targets.push(name.to_owned());
        }
        let mut score = d.and_then(|v| v.min_score);
        let mut time = d.and_then(|v| v.max_teardown_s);
        for rule in &self.decl.must_rules {
            match *rule {
                RepairScore { min_score } => {
                    score = Some(score.unwrap_or(min_score).max(min_score))
                }
                RepairTime { max_s } => time = Some(time.unwrap_or(max_s).min(max_s)),
                _ => {}
            }
        }
        if let Some(min) = score {
            s.min_score = min;
        }
        let r = analyze_repairability(self.doc, self.mesh, &s);
        let summary = format!(
            "Repair {:.1}/10 · {} s · {} steps",
            r.score,
            r.total_seconds,
            r.steps.len()
        );
        let mut data = json!(r);
        data["spec"] = json!(s);
        let mut a = Assessment::new(r, summary, data);
        a.checks(|r| &r.diagnostics);
        if time.is_some_and(|max| a.report.total_seconds as f64 > max) {
            a.issue("#REPAIR_SCORE!", "Teardown exceeds declared time");
        }
        if d.and_then(|v| v.require_non_destructive) == Some(true)
            && a.report.steps.iter().any(|s| s.destructive)
        {
            a.issue("#REPAIR_SCORE!", "Destructive disassembly required");
        }
        Ok(a)
    }

    pub fn lca(&self) -> ResultOf<LcaReport> {
        let d = self.decl.lca.as_ref();
        let grid = self.select("--grid", d.and_then(|v| v.grid.as_deref()), "eu");
        let mode = match self.select("--freight", d.and_then(|v| v.freight.as_deref()), "truck") {
            "truck" => FreightMode::Truck,
            "ocean" => FreightMode::Ocean,
            "rail" => FreightMode::Rail,
            "air" => FreightMode::Air,
            k => return Err(format!("unknown --freight {k}")),
        };
        let distance_km = self.args.number(
            "--distance-km",
            d.and_then(|v| v.distance_km).unwrap_or(500.),
        )?;
        let pct = self.args.number(
            "--recycled-pct",
            d.and_then(|v| v.recycled_pct).unwrap_or(0.),
        )?;
        if pct > 100. {
            return Err("--recycled-pct must be in 0..100".into());
        }
        let s = LcaSpec {
            grid: match grid {
                "eu" => Grid::EuAvg,
                "us" | "global" => Grid::UsAvg,
                "renewable" => Grid::LowCarbon,
                k => return Err(format!("unknown --grid {k}")),
            },
            recycled_aluminum_fraction: pct / 100.,
            freight: vec![FreightLeg { mode, distance_km }],
            ..Default::default()
        };
        let r = analyze_carbon_lca(self.doc, self.mesh, &s);
        let mut limit = d.and_then(|v| v.max_kg_co2e);
        for rule in &self.decl.must_rules {
            if let Carbon { max_kg_co2e } = *rule {
                limit = Some(limit.unwrap_or(max_kg_co2e).min(max_kg_co2e));
            }
        }
        let label = if r.diagnostics.is_empty() {
            "Total"
        } else {
            "Known subtotal"
        };
        let summary = format!("{label} {:.3} kg CO₂e · {grid} grid", r.total_kg_co2e);
        let mut data = json!(r);
        data["grid"] = json!(grid);
        data["spec"] = json!(s);
        data["kg_co2e_per_kwh"] = json!(s.grid.kg_co2e_per_kwh());
        if grid == "global" {
            data["assumption"] = json!("Global uses the US average grid proxy at 0.39 kg CO₂e/kWh");
        }
        let mut a = Assessment::new(r, summary, data);
        a.checks(|r| &r.diagnostics);
        if limit.is_some_and(|max| a.report.total_kg_co2e > max) {
            a.issue("#COMPLIANCE!", "Declared carbon budget exceeded");
        }
        Ok(a)
    }
}

fn custom_drop(
    input: &Inputs<'_>,
    spec: &PackagingSpec,
    height_mm: f64,
) -> Result<PackagingReport, String> {
    let mut r = compile_packaging(input.doc, input.mesh, spec);
    if r.drops.is_empty() {
        return Ok(r);
    }
    r.diagnostics.retain(|v| v != PACK_SHOCK);
    for drop in &mut r.drops {
        drop.result = simulate_drop(DropSpec {
            height_mm,
            ..drop.result.input
        })?;
    }
    if r.drops.iter().any(|d| d.result.diagnostic.is_some()) {
        r.diagnostics.push(PACK_SHOCK.into());
    }
    r.recommended_cushion_mm = r
        .drops
        .iter()
        .try_fold(0_f64, |m, d| Some(m.max(d.result.recommended_cushion_mm?)));
    Ok(r)
}
