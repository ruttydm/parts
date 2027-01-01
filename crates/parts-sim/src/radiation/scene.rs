use super::solver::Exchange;
use super::trace::Tracer;
use super::*;
use parts_geom::SceneMesh;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct RadiationSpec {
    pub orbit: Orbit,
    pub hot_beta_deg: f64,
    pub cold_beta_deg: f64,
    pub orbits: usize,
    pub steps_per_orbit: usize,
    pub trace: TraceSpec,
    pub coating: Coating,
    pub part_coatings: BTreeMap<u32, Coating>,
    /// Additional layers beneath the chosen finish. The remaining area
    /// is unblanketed. The exterior solar absorptance is unchanged.
    pub mli_layers: u32,
    pub mli_coverage: f64,
    pub initial_c: f64,
    pub min_temp_c: f64,
    pub max_temp_c: f64,
    /// Total powers, allocated by part surface area. Each heater ramps
    /// from zero at set point to its full rating one kelvin below it.
    pub internal_w: f64,
    pub heater_w: f64,
    pub heater_set_c: f64,
    pub specific_heat_j_kg_k: f64,
    /// If supplied, override CAD masses with this uniform areal capacity.
    pub capacity_j_m2_k: Option<f64>,
    /// Indices follow ascending mesh part IDs. No implicit contact links.
    pub links: Vec<Conductance>,
}

impl Default for RadiationSpec {
    fn default() -> Self {
        Self {
            orbit: Orbit::Leo { altitude_km: 400. },
            hot_beta_deg: 75.,
            cold_beta_deg: 0.,
            orbits: 3,
            steps_per_orbit: 96,
            trace: TraceSpec::default(),
            coating: Coating::WhiteThermalPaint,
            part_coatings: BTreeMap::new(),
            mli_layers: 0,
            mli_coverage: 1.,
            initial_c: 20.,
            min_temp_c: 0.,
            max_temp_c: 60.,
            internal_w: 0.,
            heater_w: 0.,
            heater_set_c: 5.,
            specific_heat_j_kg_k: 900.,
            capacity_j_m2_k: None,
            links: vec![],
        }
    }
}

impl RadiationSpec {
    fn validate(&self) -> Result<(), String> {
        if self.orbits == 0
            || self.steps_per_orbit < 4
            || self.trace.sun_samples == 0
            || !(-90. ..=90.).contains(&self.hot_beta_deg)
            || !(-90. ..=90.).contains(&self.cold_beta_deg)
            || !(0. ..=1.).contains(&self.mli_coverage)
            || [
                self.initial_c,
                self.heater_set_c,
                self.min_temp_c,
                self.max_temp_c,
            ]
            .iter()
            .any(|&v| !v.is_finite() || v <= -273.15)
            || self.min_temp_c >= self.max_temp_c
            || [self.internal_w, self.heater_w]
                .iter()
                .any(|&v| !v.is_finite() || v < 0.)
            || !self.specific_heat_j_kg_k.is_finite()
            || self.specific_heat_j_kg_k <= 0.
        {
            return Err("invalid orbit sampling, heat source or temperature limits".into());
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RadiationSample {
    pub time_s: f64,
    /// State of the interval ending at this time.
    pub eclipsed: bool,
    pub temperatures_c: Vec<f64>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct OrbitalCycle {
    pub beta_deg: f64,
    pub period_s: f64,
    pub eclipse_fraction: f64,
    pub t_min_c: f64,
    pub t_max_c: f64,
    pub samples: Vec<RadiationSample>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RadiationReport {
    pub hot: OrbitalCycle,
    pub cold: OrbitalCycle,
    pub t_min_c: f64,
    pub t_max_c: f64,
    pub view_factors: Option<ViewFactors>,
    /// Unobstructed view of Earth or lunar ground, in node order.
    pub planet_view: Vec<f64>,
    pub diagnostics: Vec<String>,
    /// Peak temperature per vertex, clipped to 120–420 K.
    pub vertex_risk_01: Vec<f32>,
}

/// Screen both attitudes. Invalid inputs and solver failures yield a
/// diagnostic with no view factors or samples, never a passing result.
pub fn analyze_orbital_radiation(mesh: &SceneMesh, spec: &RadiationSpec) -> RadiationReport {
    analyze(mesh, spec).unwrap_or_else(|why| RadiationReport {
        diagnostics: vec![format!("#CAL! {why}")],
        ..Default::default()
    })
}

fn analyze(mesh: &SceneMesh, spec: &RadiationSpec) -> Result<RadiationReport, String> {
    spec.validate()?;
    let tracer = Tracer::new(mesh, spec.trace)?;
    let (view, planet) = tracer.trace(spec.orbit.nadir_cos()?)?;
    let area: f64 = view.areas_m2.iter().sum();
    let mut alpha = Vec::new();
    let mut heaters = Vec::new();
    let mut nodes = Vec::new();
    if spec
        .part_coatings
        .keys()
        .any(|id| view.part_ids.binary_search(id).is_err())
    {
        return Err("coating refers to an unknown part".into());
    }
    for (&id, &a) in view.part_ids.iter().zip(&view.areas_m2) {
        let p = spec
            .part_coatings
            .get(&id)
            .unwrap_or(&spec.coating)
            .properties();
        let blanket = mli_emissivity(p.emissivity, spec.mli_layers);
        let capacity_j_k = if let Some(c) = spec.capacity_j_m2_k {
            c * a
        } else {
            let part = mesh
                .parts
                .iter()
                .find(|p| p.part_id == id)
                .ok_or("missing CAD part mass")?;
            f64::from(part.mass_g) * 0.001 * spec.specific_heat_j_kg_k
        };
        nodes.push(ThermalNode {
            emissivity: (1. - spec.mli_coverage) * p.emissivity + spec.mli_coverage * blanket,
            capacity_j_k,
            internal_w: spec.internal_w * a / area,
        });
        alpha.push(p.alpha);
        heaters.push((spec.heater_set_c + 273.15, spec.heater_w * a / area));
    }
    let network = ThermalNetwork::new(&view, &nodes, &spec.links, SPACE_K)?;
    let solar = Exchange::new(&view, alpha)?;
    let model = Model {
        spec,
        tracer,
        network,
        solar,
        heaters,
        planet: &planet,
    };
    let hot = model.cycle(spec.hot_beta_deg)?;
    let cold = if spec.hot_beta_deg == spec.cold_beta_deg {
        hot.clone()
    } else {
        model.cycle(spec.cold_beta_deg)?
    };
    let t_min_c = hot.t_min_c.min(cold.t_min_c);
    let t_max_c = hot.t_max_c.max(cold.t_max_c);
    let mut diagnostics = Vec::new();
    if t_max_c > spec.max_temp_c {
        diagnostics.push(RAD_HOT.into());
    }
    if t_min_c < spec.min_temp_c {
        diagnostics.push(RAD_COLD.into());
    }
    let mut peaks = vec![f64::NEG_INFINITY; nodes.len()];
    for s in hot.samples.iter().chain(&cold.samples) {
        for (peak, &t) in peaks.iter_mut().zip(&s.temperatures_c) {
            *peak = peak.max(t);
        }
    }
    let vertex_risk_01 = mesh
        .vertices
        .iter()
        .map(|v| {
            let i = view
                .part_ids
                .binary_search(&v.part_id)
                .expect("validated mesh patch");
            ((peaks[i] + 273.15 - 120.) / 300.).clamp(0., 1.) as f32
        })
        .collect();
    Ok(RadiationReport {
        hot,
        cold,
        t_min_c,
        t_max_c,
        diagnostics,
        vertex_risk_01,
        planet_view: planet,
        view_factors: Some(view),
    })
}

struct Model<'a> {
    spec: &'a RadiationSpec,
    tracer: Tracer,
    network: ThermalNetwork,
    solar: Exchange,
    heaters: Vec<(f64, f64)>,
    planet: &'a [f64],
}

impl Model<'_> {
    fn forcing(&self, beta: f64, phase: f64, eclipsed: bool) -> Vec<f64> {
        let env = self.spec.orbit.environment(beta, phase);
        let cos = if eclipsed {
            vec![0.; self.planet.len()]
        } else {
            self.tracer.sunlight(env.sun)
        };
        let short: Vec<_> = self
            .planet
            .iter()
            .zip(cos)
            .map(|(f, c)| SOLAR_W_M2 * c + env.reflected_w_m2 * f)
            .collect();
        // Planet radiance replaces the same solid angle of deep space.
        let long: Vec<_> = self
            .planet
            .iter()
            .map(|f| f * (env.ir_w_m2 - SIGMA * SPACE_K.powi(4)))
            .collect();
        let mut absorbed = self.solar.absorbed(&short);
        for (w, ir) in absorbed.iter_mut().zip(self.network.absorb_ir(&long)) {
            *w += ir;
        }
        absorbed
    }

    fn cycle(&self, beta_deg: f64) -> Result<OrbitalCycle, String> {
        let spec = self.spec;
        let period_s = spec.orbit.period_s();
        let eclipse_fraction = spec.orbit.eclipse_fraction(beta_deg);
        let mut t = vec![spec.initial_c + 273.15; self.planet.len()];
        let mut result = OrbitalCycle {
            beta_deg,
            period_s,
            eclipse_fraction,
            t_min_c: spec.initial_c,
            t_max_c: spec.initial_c,
            samples: vec![RadiationSample {
                time_s: 0.,
                eclipsed: false,
                temperatures_c: vec![spec.initial_c; t.len()],
            }],
        };
        // Insert both shadow contacts exactly and reuse the phase loads
        // for every revolution. No rounding of eclipse duration to steps.
        let mut boundaries: Vec<_> = (0..=spec.steps_per_orbit)
            .map(|k| k as f64 / spec.steps_per_orbit as f64)
            .collect();
        if eclipse_fraction > 0. {
            boundaries.extend([0.5 - 0.5 * eclipse_fraction, 0.5 + 0.5 * eclipse_fraction]);
            boundaries.sort_by(f64::total_cmp);
            boundaries.dedup_by(|a, b| (*a - *b).abs() < 1e-14);
        }
        let mut loads = Vec::new();
        for interval in boundaries.windows(2) {
            let phase = (interval[0] + interval[1]) * 0.5;
            let eclipsed = (phase - 0.5).abs() < 0.5 * eclipse_fraction;
            let dt = period_s * (interval[1] - interval[0]);
            loads.push((
                interval[1],
                dt,
                eclipsed,
                self.forcing(beta_deg, phase, eclipsed),
            ));
        }
        for rev in 0..spec.orbits {
            for &(end, dt, eclipsed, ref power) in &loads {
                t = self.network.newton(&t, power, dt.recip(), &self.heaters)?;
                let temperatures_c: Vec<_> = t.iter().map(|x| x - 273.15).collect();
                for &c in &temperatures_c {
                    result.t_min_c = result.t_min_c.min(c);
                    result.t_max_c = result.t_max_c.max(c);
                }
                result.samples.push(RadiationSample {
                    time_s: (rev as f64 + end) * period_s,
                    eclipsed,
                    temperatures_c,
                });
            }
        }
        Ok(result)
    }
}
