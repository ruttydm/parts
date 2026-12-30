//! Free rectangular plate, straight parallel seams. First-order inherent-strain
//! screening only. No fixture stiffness, phase transformation or interpass dwell.
use parts_geom::Vec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum WeldProcess {
    Tig,
    Mig,
    Laser,
}

impl WeldProcess {
    /// Laser voltage times current denotes rated optical power in watts.
    pub fn heat_input_j_mm(self, volts: f64, amps: f64, travel_mm_s: f64) -> f64 {
        let efficiency = match self {
            Self::Tig => 0.6,
            Self::Mig => 0.8,
            Self::Laser => 0.5,
        };
        efficiency * volts * amps / travel_mm_s
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum WeldAlloy {
    Al6061T6,
    Stainless304,
    MildSteel,
    Ti6Al4V,
}

impl WeldAlloy {
    // Linear expansion / K and volumetric heat capacity J/(mm³ K).
    fn thermal(self) -> (f64, f64) {
        match self {
            Self::Al6061T6 => (23.6e-6, 0.00243),
            Self::Stainless304 => (17.3e-6, 0.0040),
            Self::MildSteel => (12e-6, 0.00477),
            Self::Ti6Al4V => (8.6e-6, 0.00248),
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub enum WeldSide {
    Positive,
    Negative,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct WeldBead {
    pub start_mm: Vec3,
    pub end_mm: Vec3,
    /// Sign of the bending moment about the joint neutral axis.
    pub side: WeldSide,
    pub process: WeldProcess,
    pub volts: f64,
    pub amps: f64,
    pub travel_mm_s: f64,
}

impl WeldBead {
    pub fn heat_input_j_mm(&self) -> f64 {
        self.process
            .heat_input_j_mm(self.volts, self.amps, self.travel_mm_s)
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum WeldSequence {
    /// Use the supplied pass order and travel directions verbatim.
    Sequential,
    /// Opposite sides interleaved, welding from the midpoint to each end.
    Balanced,
    /// Center-out progression of four short runs directed back towards the center.
    Backstep,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WeldingSpec {
    pub alloy: WeldAlloy,
    pub thickness_mm: f64,
    pub width_mm: f64,
    pub length_mm: f64,
    pub tolerance_mm: f64,
    pub beads: Vec<WeldBead>,
    pub sequence: WeldSequence,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WeldingReport {
    pub schedule: Vec<WeldBead>,
    pub total_heat_j: f64,
    pub transverse_shrinkage_mm: f64,
    pub bow_mm: f64,
    pub angle_rad: f64,
    pub warpage_mm: f64,
    pub exceeds_tolerance: bool,
}

impl WeldingSpec {
    pub fn schedule(&self, sequence: WeldSequence) -> Vec<WeldBead> {
        let runs: &[(f32, f32)] = match sequence {
            WeldSequence::Sequential => return self.beads.clone(),
            WeldSequence::Balanced => &[(0.5, 1.), (0.5, 0.)],
            WeldSequence::Backstep => &[(0.75, 0.5), (0.25, 0.5), (1., 0.75), (0., 0.25)],
        };
        let mut positive = self.beads.iter().filter(|b| b.side == WeldSide::Positive);
        let mut negative = self.beads.iter().filter(|b| b.side == WeldSide::Negative);
        let mut out = Vec::new();
        loop {
            let pair = [positive.next(), negative.next()];
            if pair.iter().all(Option::is_none) {
                break;
            }
            for &(a, b) in runs {
                for &bead in pair.iter().flatten() {
                    let delta = bead.end_mm.sub(bead.start_mm);
                    let at = |s| bead.start_mm.add(delta.scale(s));
                    out.push(WeldBead {
                        start_mm: at(a),
                        end_mm: at(b),
                        ..*bead
                    });
                }
            }
        }
        out
    }

    pub fn evaluate(&self, sequence: WeldSequence) -> Result<WeldingReport, &'static str> {
        let t = self.thickness_mm;
        let w = self.width_mm;
        let l = self.length_mm;
        let valid = |x: f64| x.is_finite() && x > 0.;
        if ![t, w, l, self.tolerance_mm].into_iter().all(valid) || self.beads.is_empty() {
            return Err("specify plate dimensions, tolerance and at least one weld");
        }
        let schedule = self.schedule(sequence);
        let (alpha, capacity) = self.alloy.thermal();
        let mut total_heat_j = 0.;
        let mut side = Moment::default();
        let mut travel = Moment::default();
        let axis = self.beads[0].end_mm.sub(self.beads[0].start_mm).normalize();
        for bead in &schedule {
            let delta = bead.end_mm.sub(bead.start_mm);
            let len = delta.len() as f64;
            let heat = bead.heat_input_j_mm() * len;
            if ![len, bead.volts, bead.amps, bead.travel_mm_s, heat]
                .into_iter()
                .all(valid)
            {
                return Err("invalid weld geometry or process input");
            }
            total_heat_j += heat;
            side.add(
                heat,
                if bead.side == WeldSide::Positive {
                    1.
                } else {
                    -1.
                },
            );
            travel.add(heat, delta.normalize().dot(axis) as f64);
        }
        // Okerblom transverse contraction and effective longitudinal tendon
        // area from the mean absorbed line energy over the whole plate.
        let impulse = alpha * total_heat_j / (capacity * l);
        let transverse_shrinkage_mm = 0.293 * impulse / t;
        let tendon_mm2 = 0.335 * impulse;
        // I=wt³/12, contraction centroid t/4 from mid-plane, sag=k L²/8.
        // Screen directional heat buildup and opposed bending separately.
        let curvature = tendon_mm2 * (t / 4.) / (w * t.powi(3) / 12.);
        let bow_mm = curvature * l * l / 8. * travel.factor(total_heat_j);
        let angle_rad = transverse_shrinkage_mm / t * side.factor(total_heat_j);
        let warpage_mm = bow_mm + angle_rad * w / 2.;
        if !warpage_mm.is_finite() {
            return Err("weld result exceeds numerical range");
        }
        Ok(WeldingReport {
            schedule,
            total_heat_j,
            transverse_shrinkage_mm,
            bow_mm,
            angle_rad,
            warpage_mm,
            exceeds_tolerance: warpage_mm > self.tolerance_mm,
        })
    }
}

// Sequence surrogate: RMS of the running signed heat imbalance integrated
// over deposited energy. Linear ramp within each run. Normalize to the RMS
// of one uninterrupted pass. Splitting a run without reversing changes nothing.
#[derive(Default)]
struct Moment {
    current: f64,
    integral: f64,
}
impl Moment {
    fn add(&mut self, heat: f64, sign: f64) {
        let a = self.current;
        let b = a + sign * heat;
        self.integral += heat * (a * a + a * b + b * b) / 3.;
        self.current = b;
    }
    fn factor(&self, total: f64) -> f64 {
        (3. * self.integral / total.powi(3)).sqrt()
    }
}
