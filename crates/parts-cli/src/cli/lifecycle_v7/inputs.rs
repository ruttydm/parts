#![forbid(unsafe_code)]
//! Resolve command options over v7 declarations. Combine concurrent must
//! constraints at the stricter bound so an optional block cannot relax one.
use super::{Assessment, ResultOf, V4Args};
use parts_geom::SceneMesh;
use parts_lang::{PartDoc, V7Declarations, V7MustRule::*};
use parts_proof::{comply::*, env_audit::*, ergo::*};
use parts_sim::feel::*;
use serde_json::json;

pub(crate) struct Inputs<'a> {
    pub(super) doc: &'a PartDoc,
    pub(super) mesh: &'a SceneMesh,
    pub(super) args: &'a V4Args,
    pub(super) decl: V7Declarations,
}

pub(super) fn declarations(doc: &PartDoc) -> Result<V7Declarations, String> {
    let decl = parts_lang::parse_v7_declarations(&doc.source);
    let errors = decl
        .errors
        .iter()
        .chain(&doc.unit_errors)
        .chain(&doc.ref_errors)
        .cloned()
        .collect::<Vec<_>>();
    if errors.is_empty() {
        Ok(decl)
    } else {
        Err(errors.join("\n"))
    }
}

pub(super) fn finite(args: &V4Args, key: &str, default: f64) -> Result<f64, String> {
    let Some(raw) = args.get(key) else {
        return Ok(default);
    };
    raw.parse::<f64>()
        .ok()
        .filter(|n| n.is_finite() && n.abs() <= f32::MAX as f64)
        .ok_or_else(|| format!("invalid {key}: {raw}"))
}

impl<'a> Inputs<'a> {
    pub fn new(doc: &'a PartDoc, mesh: &'a SceneMesh, args: &'a V4Args) -> Result<Self, String> {
        Ok(Self {
            doc,
            mesh,
            args,
            decl: declarations(doc)?,
        })
    }
    pub(super) fn select<'b>(
        &'b self,
        key: &str,
        decl: Option<&'b str>,
        default: &'b str,
    ) -> &'b str {
        self.args.get(key).or(decl).unwrap_or(default)
    }

    pub fn comply(&self) -> ResultOf<ComplianceReport> {
        let d = self.decl.comply.as_ref();
        let required = self.decl.must_rules.iter().find_map(|r| {
            if let Comply { standard } = r {
                Some(standard.as_str())
            } else {
                None
            }
        });
        let standard = self.select(
            "--standard",
            d.and_then(|v| v.standard.as_deref()).or(required),
            "iec62368",
        );
        if !matches!(standard, "iec62368" | "en71" | "ce" | "ul94") {
            return Err(format!("unknown --standard {standard}"));
        }
        let temp = finite(self.args, "--temp-c", 40.)?;
        let limit = d.and_then(|v| v.max_touch_temp_c);
        let flame = d.and_then(|v| v.flame_rating.as_deref());
        let probe = d.and_then(|v| v.finger_probe.as_deref());
        let mut s = ComplianceSpec {
            check_all_small_parts: standard == "en71",
            require_rohs: d.and_then(|v| v.rohs).unwrap_or(standard == "ce"),
            require_ul94_v0: standard == "ul94" || flame == Some("V-0"),
            ..Default::default()
        };
        // One representative external face per part, selected by area.
        for p in &self.mesh.parts {
            if let Some(face) = self
                .mesh
                .faces
                .iter()
                .filter(|f| f.part_id == p.part_id)
                .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2))
            {
                s.touches.push(Touch {
                    face: face.path.clone(),
                    temperature_c: temp as f32,
                    duration: TouchDuration::TenSeconds,
                    reachable: true,
                });
            }
        }
        let r = audit_compliance(self.doc, self.mesh, &s);
        let summary = format!("{standard} · {} checks at {temp} °C", r.checks.len());
        let data = json!({"standard":standard,"temp_c":temp,"finger_probe":probe,"spec":s,"touches":r.touches,"probes":r.probes,"small_parts":r.small_parts,"pinches":r.pinches,
            "assumption":"Screening only. Ten-second contact on the largest face of each body. No inferred live hazards."});
        let mut a = Assessment::new(r, summary, data);
        a.checks(|r| &r.checks);
        if a.report.checks.is_empty() {
            a.issue("#COMPLIANCE!", "No assessable surfaces");
        }
        if limit.is_some_and(|max| temp > max) {
            a.issue("#BURN_RISK!", "Declared touch temperature limit exceeded");
            a.report.vertex_risk_01.fill(1.);
        }
        if probe.is_some() && a.report.probes.is_empty() {
            a.issue(
                "#FINGER_PROBE!",
                "Requested probe needs explicit openings and hazard witness points",
            );
        }
        if d.and_then(|v| v.reach) == Some(true) {
            a.issue("#COMPLIANCE!", "REACH supplier evidence required");
        }
        if flame.is_some_and(|v| v != "V-0") {
            a.issue(
                "#COMPLIANCE!",
                "Only UL94 V-0 evidence can be checked automatically",
            );
        }
        for rule in &self.decl.must_rules {
            if let Comply { standard: other } = rule
                && standard != other
            {
                a.issue(
                    "#COMPLIANCE!",
                    format!("Required {other} screen outstanding"),
                );
            }
        }
        Ok(a)
    }

    pub fn feel(&self) -> ResultOf<FeelReport> {
        let d = self.decl.feel.as_ref();
        let mechanism = self.select(
            "--mechanism",
            d.and_then(|v| v.mechanism.as_deref()),
            "snap_dome",
        );
        let kind = match mechanism {
            "snap_dome" => MechanismFeelKind::SnapDome,
            "cantilever" => MechanismFeelKind::CantileverButton,
            "detent" => MechanismFeelKind::BallDetent,
            k => return Err(format!("unknown --mechanism {k}")),
        };
        let requested = self
            .args
            .get("--material")
            .or_else(|| d.and_then(|v| v.sound_material.as_deref()));
        let mut assumption = None;
        let material = match requested {
            Some("aluminum") => SoundMaterial::Aluminum6061,
            Some("steel") => SoundMaterial::Steel,
            Some("abs") => SoundMaterial::Abs,
            Some("pc") => {
                assumption = Some("PC uses the ABS acoustic proxy");
                SoundMaterial::Abs
            }
            Some("petg") => SoundMaterial::Petg,
            Some("tpu") => SoundMaterial::Tpu,
            Some(k) => return Err(format!("unknown --material {k}")),
            None => SoundMaterial::from_name(&self.doc.material).unwrap_or_else(|| {
                assumption = Some("Unlisted material uses the ABS acoustic proxy");
                SoundMaterial::Abs
            }),
        };
        let mut peak = d.and_then(|v| v.peak_force_n);
        let mut snap = d.and_then(|v| v.min_snap_ratio);
        for rule in &self.decl.must_rules {
            match *rule {
                FeelPeakForce { max_n } => peak = Some(peak.unwrap_or(max_n).min(max_n)),
                FeelSnapRatio { min_ratio } => {
                    snap = Some(snap.unwrap_or(min_ratio).max(min_ratio))
                }
                _ => {}
            }
        }
        let s = FeelSpec {
            kind,
            material: Some(material),
            peak_range_n: peak.map(|n| [0., n]),
            min_snap_ratio: snap,
            ..Default::default()
        };
        let r = analyze_tactile_and_sound(self.doc, self.mesh, &s);
        let target = d.and_then(|v| v.target_t60_ms);
        let summary = r.tactile.as_ref().map_or_else(
            || "Tactile analysis incomplete".into(),
            |t| {
                format!(
                    "{mechanism} · {:.2} N peak · {:.0}% snap",
                    t.peak_force_n,
                    t.snap_ratio * 100.
                )
            },
        );
        let data = json!({"spec":s,"mechanism":mechanism,"material":requested,"assumption":assumption,"target_t60_ms":target,"curve":r.curve,"tactile":r.tactile,"sound":r.sound,"sample_rate_hz":r.sample_rate_hz,"diagnostics":r.diagnostics});
        let mut a = Assessment::new(r, summary, data);
        if let (Some(t), Some(sound)) = (target, &a.report.sound)
            && sound.t60_ms > t
        {
            a.issue("#FEEL!", format!("Decay exceeds {t} ms target"));
        }
        Ok(a)
    }

    // A modeled socket may be split into shank, head and rim. In that case
    // the rim carries the actual tool entry plane. Bind it only if the BOM
    // uniquely identifies a matching set of socket screws.
    fn tool_mesh(&self) -> std::borrow::Cow<'_, SceneMesh> {
        use parts_geom::PartKind;
        use std::borrow::Cow;
        let mut skus = self
            .doc
            .bought
            .iter()
            .filter(|b| b.sku.starts_with("din912/"));
        let Some(line) = skus.next() else {
            return Cow::Borrowed(self.mesh);
        };
        let rim = |p: &parts_geom::PartInstance| p.name.starts_with("socket_cap_rims_");
        if skus.next().is_some()
            || line.qty == 0
            || self.mesh.parts.iter().filter(|p| rim(p)).count() != line.qty as usize
            || self
                .mesh
                .parts
                .iter()
                .any(|p| matches!(&p.kind,PartKind::Bought{sku} if sku==&line.sku))
        {
            return Cow::Borrowed(self.mesh);
        }
        let mut mesh = self.mesh.clone();
        for p in mesh.parts.iter_mut().filter(|p| rim(p)) {
            p.kind = PartKind::Bought {
                sku: line.sku.clone(),
            };
        }
        Cow::Owned(mesh)
    }

    pub fn ergo(&self) -> ResultOf<ErgoReport> {
        let d = self.decl.ergo.as_ref();
        let percentile = self.select(
            "--percentile",
            d.and_then(|v| v.percentile.as_deref()),
            "p50_mixed",
        );
        let index = match percentile {
            "p5_female" => 0,
            "p50_mixed" => 1,
            "p95_male" => 2,
            k => return Err(format!("unknown --percentile {k}")),
        };
        let tool = self.select("--tool", d.and_then(|v| v.tool.as_deref()), "hex_key");
        let grip = GripSpec {
            center_mm: self.mesh.bounds.center(),
            ..Default::default()
        };
        let s = ErgoSpec {
            grip: Some(grip),
            ..Default::default()
        };
        let tool_mesh = self.tool_mesh();
        let r = audit_ergo_and_tools(self.doc, &tool_mesh, &s);
        let hand = r.grip.as_ref().map(|g| &g.hands[index]);
        let access = match tool {
            "hex_key" => r
                .fasteners
                .iter()
                .map(|f| f.key_axial_clear && f.max_swing_deg >= 60.)
                .collect::<Vec<_>>(),
            "screwdriver" => r.fasteners.iter().map(|f| f.driver_clear).collect(),
            "solder_iron" => r
                .solder_sites
                .iter()
                .map(|f| f.clear_approaches > 0)
                .collect(),
            k => return Err(format!("unknown --tool {k}")),
        };
        let mut swing = d.and_then(|v| v.min_wrench_swing_deg);
        for rule in &self.decl.must_rules {
            if let WrenchSwing { min_deg } = *rule {
                swing = Some(swing.unwrap_or(min_deg).max(min_deg));
            }
        }
        let summary = format!(
            "{percentile} · {tool} · {}/{} clear",
            access.iter().filter(|v| **v).count(),
            access.len()
        );
        let data = json!({"spec":s,"tool":tool,"percentile":percentile,"hand":hand,"access":access,"grip":r.grip,"fasteners":r.fasteners,"solder_sites":r.solder_sites,
        "socket_rims_from_bom":matches!(tool_mesh,std::borrow::Cow::Owned(_)),
        "assumption":"Reference grip at the model center. The full audit includes all discovered tools and hands."});
        let mut a = Assessment::new(r, summary, data);
        a.checks(|r| &r.checks);
        if access.is_empty() {
            a.issue("#TOOL_ACCESS!", format!("No {tool} sites identified"));
        }
        if let Some(min) = swing
            && (a.report.fasteners.is_empty()
                || a.report
                    .fasteners
                    .iter()
                    .any(|f| f64::from(f.max_swing_deg) < min))
        {
            a.issue("#WRENCH_SWING!", format!("Cannot verify {min}° minimum"));
        }
        if let Some(max) = d.and_then(|v| v.max_wrist_torque_nm)
            && a.report
                .grip
                .as_ref()
                .is_none_or(|g| f64::from(g.wrist_torque_nm) > max)
        {
            a.issue("#ERGO_TORQUE!", format!("Cannot verify {max} N·m maximum"));
        }
        Ok(a)
    }

    pub fn env(&self) -> ResultOf<EnvAuditReport> {
        let d = self.decl.env.as_ref();
        let name = self.select(
            "--environment",
            d.and_then(|v| v.environment.as_deref()),
            "indoor",
        );
        let environment = match name {
            "indoor" => Environment::Indoor,
            "outdoor" | "industrial" => Environment::OutdoorHumid,
            "marine" => Environment::Marine,
            k => return Err(format!("unknown --environment {k}")),
        };
        let exposure = self.select(
            "--exposure",
            d.and_then(|v| v.exposure.as_deref()),
            if name == "marine" {
                "salt_spray"
            } else {
                "none"
            },
        );
        let mut exposures = match exposure {
            "none" => vec![],
            "acetone" => vec![Exposure::Acetone],
            "ipa" => vec![Exposure::Ipa],
            "fuel" => vec![Exposure::Gasoline],
            "salt_spray" => vec![Exposure::Saltwater],
            "oil" => vec![Exposure::EngineOil],
            k => return Err(format!("unknown --exposure {k}")),
        };
        let hours = self.args.number(
            "--uv-hours",
            d.and_then(|v| v.uv_hours)
                .unwrap_or(if matches!(name, "outdoor" | "marine") {
                    1000.
                } else {
                    0.
                }),
        )?;
        if hours > 0. {
            exposures.push(Exposure::OutdoorUv);
        }
        let s = EnvAuditSpec {
            environment,
            exposures,
            ..Default::default()
        };
        let mut r = audit_environment(self.doc, self.mesh, &s);
        let mut limit = d.and_then(|v| v.max_galvanic_v);
        for rule in &self.decl.must_rules {
            if let Galvanic { max_v } = *rule {
                limit = Some(limit.unwrap_or(max_v).min(max_v));
            }
        }
        let mut failed = false;
        for pair in &r.pairs {
            if !pair.isolated && limit.is_some_and(|v| pair.delta_v > v) {
                failed = true;
                for p in self
                    .mesh
                    .parts
                    .iter()
                    .filter(|p| p.name == pair.anode || p.name == pair.cathode)
                {
                    for (v, risk) in self.mesh.vertices.iter().zip(&mut r.vertex_risk_01) {
                        if v.part_id == p.part_id {
                            *risk = 1.;
                        }
                    }
                }
            }
        }
        let summary = format!(
            "{name} · {} pairs · {} polymer checks",
            r.pairs.len(),
            r.polymers.len()
        );
        let data = json!({"spec":s,"environment":name,"exposure":exposure,"uv_hours":hours,"pairs":r.pairs,"polymers":r.polymers,
        "assumption":"Positive UV hours enable a qualitative exposure screen. Industrial uses humid conditions. Salt spray uses saltwater."});
        let mut a = Assessment::new(r, summary, data);
        a.checks(|r| &r.checks);
        if failed {
            a.issue("#GALVANIC!", "Declared potential difference exceeded");
        }
        if a.report.checks.is_empty() && a.report.pairs.is_empty() && a.report.polymers.is_empty() {
            a.issue("#CAL!", "No applicable galvanic pair or polymer exposure");
        }
        Ok(a)
    }
}
