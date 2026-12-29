//! Latin hypercube design for training. Independent uniform draws for
//! calibration and validation preserve exchangeability across held-out designs.
#![forbid(unsafe_code)]
use super::{
    Domain, RelativeL2, TrainedSurrogate,
    conformal::{Calibration, estimate},
    deeponet::{DeepONet, Sample},
    tensor::SplitMix64,
};
use crate::{
    ChtConfig, CoolingFan, FeaConfig, FilamentKind, SimInputs, simulate,
    solve_conjugate_heat_transfer_on_mesh, solve_h8_mesh_fea,
};
use parts_geom::SceneMesh;
use parts_lang::{DagCache, ModelKind, PartDoc, build_scene_incremental};
use std::collections::BTreeMap;

#[derive(Clone, Debug)]
pub struct SurrogateTrainSpec {
    pub seed: u64,
    pub train_samples: usize,
    pub calibration_samples: usize,
    pub validation_samples: usize,
    /// Number of training designs with an H8 solution. Calibration uses
    /// nine independent solves, validation uses up to four.
    pub field_samples: usize,
    pub epochs: usize,
    pub inputs: SimInputs,
}

impl Default for SurrogateTrainSpec {
    fn default() -> Self {
        Self {
            seed: 5895,
            train_samples: 128,
            calibration_samples: 40,
            validation_samples: 32,
            field_samples: 12,
            epochs: 140,
            inputs: SimInputs::default(),
        }
    }
}

fn designs(d: &Domain, n: usize, lhs: bool, rng: &mut SplitMix64) -> Vec<BTreeMap<String, f32>> {
    let mut rows = vec![BTreeMap::new(); n];
    for (name, lo, hi) in &d.bounds {
        let mut bins: Vec<_> = (0..n).collect();
        if lhs {
            for i in (1..n).rev() {
                bins.swap(i, rng.next_u64() as usize % (i + 1));
            }
        }
        for (row, k) in rows.iter_mut().zip(bins) {
            let t = if lhs {
                (k as f32 + rng.uniform()) / n as f32
            } else {
                rng.uniform()
            };
            row.insert(name.clone(), (lo + t * (hi - lo)).clamp(*lo, *hi));
        }
    }
    rows
}

/// Lump declared sources and fans into the existing single-source CHT model.
fn temperature(doc: &PartDoc, mesh: &SceneMesh, params: &BTreeMap<String, f32>) -> f32 {
    let mut cfg = ChtConfig::default();
    if doc.heat_sources.is_empty() {
        return cfg.ambient_c as f32;
    }
    cfg.heat_source.power_w = doc.heat_sources.iter().map(|s| f64::from(s.power_w)).sum();
    if doc.fans.is_empty() {
        cfg.fan = CoolingFan::passive();
    } else {
        cfg.fan.flow_cfm = doc.fans.iter().map(|s| f64::from(s.flow_cfm)).sum();
    }
    let size = mesh.bounds.size();
    cfg.enclosure_length_mm = size.x.into();
    cfg.enclosure_width_mm = size.y.into();
    cfg.enclosure_height_mm = size.z.into();
    if let Some(&v) = params.get("wall") {
        cfg.wall_thickness_mm = v.into();
    }
    solve_conjugate_heat_transfer_on_mesh(&cfg, mesh).max_soc_c as f32
}

fn harvest(
    doc: &PartDoc,
    spec: &SurrogateTrainSpec,
    d: &Domain,
    rows: Vec<BTreeMap<String, f32>>,
    fields: usize,
) -> Result<Vec<Sample>, String> {
    let mut cache = DagCache::new();
    let mut out = Vec::with_capacity(rows.len());
    for (i, p) in rows.into_iter().enumerate() {
        let (mesh, _) = build_scene_incremental(doc, &p, spec.inputs.latch_angle_deg, &mut cache)?;
        // Every root is unique. Bound the lifetime of cached tessellations.
        if i % 4 == 3 {
            cache.clear();
        }
        let sim = simulate(doc, &mesh, &p, &spec.inputs);
        let y = [
            sim.safety_factor_xy,
            sim.safety_factor_z,
            sim.deflection_mm,
            mesh.total_mass_g,
            temperature(doc, &mesh, &p),
        ];
        if y.iter().any(|v| !v.is_finite() || *v < 0.0) {
            return Err("invalid global simulation target".into());
        }
        let mut field = Vec::new();
        if i < fields {
            // Some load/support selection paths inspect doc.params.
            let mut design = doc.clone();
            for param in &mut design.params {
                param.value = p[&param.name];
            }
            let fea = solve_h8_mesh_fea(
                &design,
                &mesh,
                &FeaConfig {
                    target_voxels_longest: 10,
                    load_n: spec.inputs.load_n,
                    material: FilamentKind::from_material_str(&doc.material),
                    ..Default::default()
                },
            );
            let stress = fea.stress_field.vertex_stress_01;
            if stress.is_empty()
                || stress.len() != mesh.vertices.len()
                || !fea.residual.is_finite()
                || fea.residual > 1e-3
                || !fea.peak_von_mises_mpa.is_finite()
                || fea.peak_von_mises_mpa <= 0.0
            {
                return Err(format!(
                    "invalid H8 field at design {i}, residual {}",
                    fea.residual
                ));
            }
            let lo = mesh.bounds.min.to_array();
            let size = mesh.bounds.size().to_array();
            let count = stress.len().min(128);
            for k in 0..count {
                let j = k * stress.len() / count;
                let v = mesh.vertices[j].pos;
                let coord = std::array::from_fn(|a| {
                    (2.0 * ((v[a] - lo[a]) / size[a].max(1e-8)) - 1.0).clamp(-1.0, 1.0)
                });
                if !stress[j].is_finite() || !coord.iter().all(|v| v.is_finite()) {
                    return Err("non-finite field".into());
                }
                field.push((coord, stress[j]));
            }
        }
        out.push(Sample {
            x: d.features(&p).ok_or("invalid sample")?,
            y,
            field,
        });
    }
    Ok(out)
}

fn metrics(models: &[DeepONet; 3], samples: &[Sample]) -> Result<RelativeL2, String> {
    let mut err = [0.0f64; 6];
    let mut den = [0.0f64; 6];
    let mut field_designs = 0;
    for s in samples {
        let coords: Vec<_> = s.field.iter().map(|p| p.0).collect();
        let pred = estimate(models, &s.x, &coords);
        let mut add = |j: usize, v: f32, t: f32| {
            err[j] += (f64::from(v) - f64::from(t)).powi(2);
            den[j] += f64::from(t).powi(2);
        };
        for j in 0..5 {
            add(j, pred.mean[j], s.y[j]);
        }
        if !s.field.is_empty() {
            field_designs += 1;
        }
        for (v, (_, t)) in pred.field.into_iter().zip(&s.field) {
            add(5, v, *t);
        }
    }
    let rel = |j: usize| (err[j] / den[j].max(1e-24)).sqrt() as f32;
    if !(0..6).all(|j| rel(j).is_finite()) {
        return Err("non-finite training metrics".into());
    }
    Ok(RelativeL2 {
        globals: std::array::from_fn::<_, 5, _>(rel).into(),
        field: rel(5),
        designs: samples.len(),
        field_designs,
    })
}

pub fn distill_surrogate_for_doc(
    doc: &PartDoc,
    spec: &SurrogateTrainSpec,
) -> Result<TrainedSurrogate, String> {
    if spec.train_samples < spec.field_samples
        || spec.field_samples == 0
        || spec.calibration_samples < 9
        || spec.validation_samples == 0
        || spec.epochs == 0
        || doc.params.is_empty()
        || doc.params.len() > 256
        || !spec.inputs.load_n.is_finite()
        || spec.inputs.load_n <= 0.0
        || !spec.inputs.latch_angle_deg.is_finite()
        || !spec.inputs.snap_force_n.is_finite()
    {
        return Err("invalid parameters, load or surrogate split sizes".into());
    }
    let mut domain = Domain {
        bounds: vec![],
        bearing: doc.model_kind == ModelKind::BearingBlock,
    };
    for p in &doc.params {
        if p.name.is_empty()
            || !(p.max - p.min).is_finite()
            || p.max < p.min
            || domain.bounds.iter().any(|(name, _, _)| *name == p.name)
        {
            return Err("invalid parameter bounds".into());
        }
        domain.bounds.push((p.name.clone(), p.min, p.max));
    }
    let mut rng = SplitMix64(spec.seed);
    let mut draw = |n, lhs, fields| {
        harvest(
            doc,
            spec,
            &domain,
            designs(&domain, n, lhs, &mut rng),
            fields,
        )
    };
    let train = draw(spec.train_samples, true, spec.field_samples)?;
    let cal = draw(spec.calibration_samples, false, 9)?;
    let val = draw(spec.validation_samples, false, 4)?;
    let models = std::array::from_fn(|_| DeepONet::train(&train, spec.epochs, rng.next_u64()));
    let calibration = Calibration::fit(&models, &train, &cal);
    let mut covered = [0usize; 5];
    for s in &val {
        let e = estimate(&models, &s.x, &[]);
        for (i, c) in covered.iter_mut().enumerate() {
            *c += usize::from((e.mean[i] - s.y[i]).abs() <= calibration.radius[i]);
        }
    }
    Ok(TrainedSurrogate {
        validation_coverage_90: covered.map(|n| n as f32 / val.len() as f32).into(),
        train: metrics(&models, &train)?,
        validation: metrics(&models, &val)?,
        models,
        calibration,
        domain,
    })
}
