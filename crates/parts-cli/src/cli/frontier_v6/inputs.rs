#![forbid(unsafe_code)]

//! Resolve solver inputs once for CLI, MCP, Studio and headless rendering.
use super::{PartDoc, SceneMesh, V4Args, surrogate};
use parts_lang::V6Declarations;
use parts_sim::{
    battery::*, compressible::*, durability::*, em_fdtd::*, mpm_sph::*, multiphase::*,
};

pub(crate) struct Inputs<'a> {
    args: &'a V4Args,
    pub decl: V6Declarations,
}

impl<'a> Inputs<'a> {
    pub fn new(doc: &PartDoc, args: &'a V4Args) -> Result<Self, String> {
        let decl = parts_lang::parse_v6_declarations(&doc.source);
        if !decl.errors.is_empty() {
            return Err(decl.errors.join("\n"));
        }
        if !doc.unit_errors.is_empty() || !doc.ref_errors.is_empty() {
            return Err(format!(
                "unresolved design inputs: {:?} {:?}",
                doc.unit_errors, doc.ref_errors
            ));
        }
        Ok(Self { args, decl })
    }

    fn positive(&self, flag: &str, default: f64) -> Result<f64, String> {
        let n = self.args.number(flag, default)?;
        if n == 0. {
            return Err(format!("{flag} must be positive"));
        }
        Ok(n)
    }

    fn count<T: std::str::FromStr + Default + PartialEq>(
        &self,
        key: &str,
        default: T,
    ) -> Result<T, String> {
        match self.args.get(key) {
            None => Ok(default),
            Some(raw) => raw
                .parse()
                .ok()
                .filter(|n| *n != T::default())
                .ok_or_else(|| format!("{key} requires a positive integer")),
        }
    }

    pub fn em(&self, doc: &PartDoc, mesh: &SceneMesh) -> Result<EmFdtdSpec, String> {
        let d = self.decl.em.as_ref();
        if let Some(standard) = d.and_then(|v| v.standard.as_deref())
            && !matches!(
                standard.to_ascii_lowercase().as_str(),
                "cispr32_class_b" | "fcc_part15_class_b" | "fcc15_class_b"
            )
        {
            return Err(format!("unsupported EMI standard {standard}"));
        }
        let mut s = EmFdtdSpec::default();
        s.frequency_hz = self.positive(
            "--freq-ghz",
            d.and_then(|v| v.freq_ghz).unwrap_or(s.frequency_hz / 1e9),
        )? * 1e9;
        let width = self
            .args
            .number("--seam-mm", d.and_then(|v| v.seam_gap_mm).unwrap_or(0.))?;
        if width > 0. {
            s.seam = Some(seam(doc, mesh, &s, width)?);
        }
        Ok(s)
    }

    pub fn analyze_em(&self, doc: &PartDoc, mesh: &SceneMesh, spec: &EmFdtdSpec) -> EmFdtdReport {
        let mut report = analyze_enclosure_emi(doc, mesh, spec);
        if let Some(standard) = self.decl.em.as_ref().and_then(|d| d.standard.as_deref()) {
            let screen = if standard.eq_ignore_ascii_case("cispr32_class_b") {
                "CISPR 32"
            } else {
                "FCC Part 15"
            };
            let selected = |msg: &String| !msg.starts_with("#EMI_LEAK!") || msg.contains(screen);
            report.diagnostics.retain(selected);
            if let Some(p) = &mut report.radiation {
                p.diagnostics.retain(selected);
            }
        }
        report
    }

    pub fn mpm(&self) -> Result<(MpmSpec, f64), String> {
        let d = self.decl.mpm.as_ref();
        let mut s = MpmSpec::default();
        let h = self.positive(
            "--drop-m",
            d.and_then(|v| v.drop_height_m).unwrap_or(64. / 19.62),
        )?;
        s.initial_velocity_m_s[2] = -(19.62 * h).sqrt();
        match d.and_then(|v| v.material.as_deref()) {
            Some("pla_brittle") => {
                s.material = MpmMaterial {
                    density_kg_m3: 1200.,
                    mu_pa: 8e8,
                    lambda_pa: 1.2e9,
                    model: SolidModel::NeoHookean,
                    damage: DamageLaw::Rankine {
                        tensile_pa: 12e6,
                        fracture_j_m2: 40.,
                    },
                }
            }
            Some("tpu_95a") => s.material.model = SolidModel::Ogden { alpha: 3. },
            _ => {}
        }
        Ok((s, h))
    }

    pub fn multiphase(&self) -> Result<MultiphaseSpec, String> {
        let d = self.decl.multiphase.as_ref();
        let mut s = MultiphaseSpec::default();
        let ip67 = self.args.get("--ip67").is_some();
        let ip68 = self.args.get("--ip68").is_some();
        if ip67 && ip68 {
            return Err("select either --ip67 or --ip68".into());
        }
        let custom = ip68
            || (!ip67
                && (self.args.get("--depth-m").is_some()
                    || d.and_then(|v| v.ip_rating.as_deref()) == Some("ip68")
                    || d.and_then(|v| v.depth_m).is_some_and(|x| x != 1.)));
        let depth = self.positive(
            "--depth-m",
            d.and_then(|v| v.depth_m)
                .unwrap_or(if custom { 2. } else { 1. }),
        )?;
        if ip67 && self.args.get("--depth-m").is_some() && depth != 1. {
            return Err("IP67 requires 1 m, use --ip68 for custom depth".into());
        }
        if custom {
            s.seal.immersion = Immersion::Ip68 { depth_m: depth };
        }
        s.seal.gasket = match d.and_then(|v| v.gasket.as_deref()) {
            Some("flat" | "epdm") => GasketKind::Flat,
            Some("o_ring" | "oring" | "o-ring") | None => GasketKind::ORing,
            Some(k) => return Err(format!("unsupported gasket {k}")),
        };
        if let Some(pct) = d.and_then(|v| v.squeeze_pct) {
            s.seal.gap_mm = s.seal.free_height_mm * (1. - pct / 100.);
        }
        s.plate.heat_w = self.positive(
            "--heat-w",
            d.and_then(|v| v.heat_w).unwrap_or(s.plate.heat_w),
        )?;
        Ok(s)
    }

    pub fn battery(&self) -> Result<BatteryPackSpec, String> {
        let d = self.decl.battery.as_ref();
        let cell = match self
            .args
            .get("--chemistry")
            .or_else(|| d.and_then(|v| v.chemistry.as_deref()))
            .unwrap_or("nmc811")
        {
            "nmc811" => CellChemistry::Nmc811Cyl21700,
            "lfp" => CellChemistry::LfpPrismatic,
            "nca" => CellChemistry::Nca18650,
            "lipo" => CellChemistry::LiPoDrone,
            k => return Err(format!("unknown --chemistry {k}")),
        };
        let mut s = BatteryPackSpec {
            cell,
            ..Default::default()
        };
        let fw = &mut s.firewall;
        fw.barrier = match d.and_then(|v| v.barrier.as_deref()) {
            None | Some("aerogel" | "silica_aerogel") => Barrier::SilicaAerogel,
            Some("mica") => Barrier::Mica,
            Some("air" | "air_gap") => Barrier::AirGap,
            Some("silicone" | "silicone_pad") => Barrier::SiliconePad,
            Some("fr4") => Barrier::Fr4,
            Some("wax" | "phase_change_wax") => Barrier::PhaseChangeWax,
            Some(k) => return Err(format!("unsupported barrier {k}")),
        };
        if let Some(n) = d.and_then(|v| v.cells) {
            if n > 4096 {
                return Err("maximum 4096 cells".into());
            }
            // The documented EV fixture has two bays of four. Other counts use a row.
            fw.grid = if n == 8 { [4, 2, 1] } else { [n, 1, 1] };
        }
        fw.thickness_mm = self.args.number(
            "--barrier-mm",
            d.and_then(|v| v.barrier_mm).unwrap_or(fw.thickness_mm),
        )?;
        if !(0.05..=100.).contains(&fw.thickness_mm) {
            return Err("--barrier-mm must be in 0.05..100".into());
        }
        s.swelling.cycles = self.count(
            "--cycles",
            d.and_then(|v| v.cycles).unwrap_or(s.swelling.cycles),
        )?;
        Ok(s)
    }

    pub fn flow(&self, doc: &PartDoc) -> Result<CompressibleSpec, String> {
        let d = self.decl.compressible.as_ref();
        let mut s = NozzleSpec::default();
        if doc.title.to_lowercase().contains("aerospike") {
            s.kind = NozzleKind::Aerospike;
        }
        if d.and_then(|v| v.gas.as_deref()) == Some("methalox") {
            s.gas = Gas::EXHAUST;
        }
        s.exit_area_ratio = self.positive(
            "--area-ratio",
            d.and_then(|v| v.area_ratio).unwrap_or(s.exit_area_ratio),
        )?;
        s.chamber_pressure_pa = self.positive(
            "--chamber-bar",
            d.and_then(|v| v.chamber_bar)
                .unwrap_or(s.chamber_pressure_pa / 1e5),
        )? * 1e5;
        if s.exit_area_ratio <= 1. || s.chamber_pressure_pa <= s.ambient_pressure_pa {
            return Err("area ratio must exceed 1 and chamber pressure must exceed 0.5 bar".into());
        }
        // The quasi-1D nozzle solves for inlet Mach. A prescribed Mach requires
        // the planar solver, with the same profile and reservoir conditions.
        if self.args.get("--mach").is_some() || d.and_then(|v| v.mach_inlet).is_some() {
            let m = self
                .args
                .number("--mach", d.and_then(|v| v.mach_inlet).unwrap_or(0.))?;
            let mut f = FlowSpec::wedge(1., 0., 32, 8);
            f.gas = s.gas;
            f.inlet = s
                .gas
                .isentropic(s.chamber_pressure_pa, s.chamber_temperature_k, m);
            f.length_m = s.length_m;
            f.open_top = false;
            f.outlet_pressure_pa = Some(s.ambient_pressure_pa);
            f.duration_s = 2. * s.length_m / (f.inlet.u() + f.inlet.sound_speed(s.gas));
            for (i, w) in f.walls_m.iter_mut().enumerate() {
                let half = 0.5 * s.area(i as f64 * s.length_m / 32.) / s.throat_area_m2.sqrt();
                *w = [-half, half];
            }
            return Ok(CompressibleSpec::Planar(f));
        }
        Ok(CompressibleSpec::Nozzle(s))
    }

    pub fn durability(&self, doc: &PartDoc) -> Result<(DurabilitySpec, f64), String> {
        let d = self.decl.durability.as_ref();
        let mut s = DurabilitySpec::default();
        let years = self.positive("--years", d.and_then(|v| v.years).unwrap_or(10.))?;
        let cycles = self.count("--cycles", d.and_then(|v| v.cycles).unwrap_or(0))?;
        if cycles > 0 {
            s.paris.cycles_per_year = cycles as f64 / years;
            s.paris.target_cycles = cycles as f64;
        } else {
            s.paris.target_cycles = years * s.paris.cycles_per_year;
        }
        let m = &mut s.moisture;
        m.temp_c = d.and_then(|v| v.temp_c).unwrap_or(m.temp_c);
        m.rh_percent = self
            .args
            .number("--rh-pct", d.and_then(|v| v.rh_pct).unwrap_or(m.rh_percent))?;
        if m.rh_percent > 100. {
            return Err("--rh-pct must be in 0..100".into());
        }
        if let Some(layup) = d.and_then(|v| v.layup.as_deref()) {
            let material = match MoistureMaterial::from_name(&doc.material) {
                Some(MoistureMaterial::Pa12Cf) => Lamina::SHORT_PA12_CF,
                Some(MoistureMaterial::GlassEpoxy) => Lamina::E_GLASS_EPOXY,
                _ => Lamina::CARBON_EPOXY,
            };
            let mut l = LaminateSpec::quasi_isotropic(material, 0.125);
            let angles = layup
                .trim_end_matches('s')
                .strip_prefix('[')
                .and_then(|v| v.strip_suffix(']'))
                .ok_or("expected [angle/angle] or [angle/angle]s")?;
            l.plies = angles
                .split('/')
                .map(|v| {
                    let angle_deg = v
                        .trim()
                        .parse::<f64>()
                        .ok()
                        .filter(|x| x.is_finite())
                        .ok_or("invalid ply angle")?;
                    Ok::<_, String>(Ply {
                        angle_deg,
                        ..l.plies[0]
                    })
                })
                .collect::<Result<_, _>>()?;
            if layup.ends_with('s') {
                l.plies.extend(l.plies.clone().into_iter().rev());
            }
            s.laminate = Some(l);
        }
        Ok((s, years))
    }

    pub fn training(&self) -> Result<surrogate::SurrogateTrainSpec, String> {
        let mut s = surrogate::SurrogateTrainSpec::default();
        s.train_samples = self.count(
            "--samples",
            self.decl
                .surrogate
                .as_ref()
                .and_then(|v| v.samples)
                .unwrap_or(s.train_samples),
        )?;
        // The serialized model stores split sizes in u64, but training also
        // allocates several arrays indexed by the requested design count.
        if std::alloc::Layout::array::<std::collections::BTreeMap<String, f32>>(s.train_samples)
            .is_err()
        {
            return Err("--samples exceeds the addressable training set size".into());
        }
        s.field_samples = s.field_samples.min(s.train_samples);
        Ok(s)
    }
}

// Use the solver's grid spacing and padding to locate a real conductive edge.
// A dielectric-only part cannot support a PEC seam.
fn seam(
    doc: &PartDoc,
    mesh: &SceneMesh,
    s: &EmFdtdSpec,
    width_mm: f64,
) -> Result<SlotSeam, String> {
    let span = mesh.bounds.size().to_array().map(f64::from);
    let cell = span.into_iter().fold(0., f64::max) / 18.;
    if !cell.is_finite() || cell <= 0. {
        return Err("empty electromagnetic domain".into());
    }
    let pad = s.pml_layers + 4;
    let cells = span.map(|x| (x / cell).ceil() as usize + 2 * pad);
    let origin = mesh
        .bounds
        .min
        .to_array()
        .map(|x| f64::from(x) - pad as f64 * cell);
    let mut grid = YeeGrid::new(
        cells,
        [cell / 1000.; 3],
        s.courant,
        Boundary::Open(Cpml::new(s.pml_layers)),
    );
    voxelize_scene(&mut grid, doc, mesh, origin)?;
    for z in (pad..=cells[2] - pad).rev() {
        for y in pad..=cells[1] - pad {
            for x in pad..=cells[0] - pad {
                let start = [x, y, z];
                for across in 0..3 {
                    if grid.is_pec(start, across) {
                        let seam = SlotSeam {
                            start,
                            along: (across + 1) % 3,
                            across,
                            segments: 1,
                            width_m: width_mm / 1000.,
                            wall_m: 0.001,
                            contact_s: 0.,
                            bridge_h: None,
                        };
                        if grid.open_seam(seam).is_ok() {
                            return Ok(seam);
                        }
                    }
                }
            }
        }
    }
    Err("#REF! no continuous conductive sheet for the requested seam".into())
}
