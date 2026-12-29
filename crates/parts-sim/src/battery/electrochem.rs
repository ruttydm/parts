//! Positive current discharges the cell. All temperatures in the API are °C.
use super::chemistry::{CellChemistry, R, T_REF, anode_v};
use serde::{Deserialize, Serialize};

const N: usize = 12;
const FARADAY: f64 = 96485.332;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct LoadStep {
    pub c_rate: f64,
    pub duration_s: f64,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct OperatingPoint {
    pub initial_soc: f64,
    pub ambient_c: f64,
    pub cooling_w_k: f64,
    pub cycles: u32,
    pub calendar_days: f64,
    pub aging_temp_c: f64,
    pub step_s: f64,
}

impl Default for OperatingPoint {
    fn default() -> Self {
        Self {
            initial_soc: 1.,
            ambient_c: 25.,
            cooling_w_k: 0.18,
            cycles: 0,
            calendar_days: 0.,
            aging_temp_c: 25.,
            step_s: 1.,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct BatterySample {
    pub time_s: f64,
    pub soc: f64,
    pub current_a: f64,
    pub ocv_v: f64,
    pub terminal_v: f64,
    pub polarization_v: [f64; 2],
    pub electrolyte_v: f64,
    pub kinetic_v: f64,
    pub surface_mol_m3: [f64; 2],
    /// Before and after this integration interval.
    pub start_c: f64,
    pub temp_c: f64,
    pub irreversible_w: f64,
    pub reversible_w: f64,
    pub heat_w: f64,
    pub loss_w: f64,
    pub plating_risk: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StopReason {
    ProfileEnd,
    VoltageLimit,
    ChargeLimit,
    SurfaceLimit,
    OverTemperature,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DischargeReport {
    pub samples: Vec<BatterySample>,
    pub available_ah: f64,
    pub capacity_fade: f64,
    /// Signed integrals. Charging subtracts from delivered energy and charge.
    pub delivered_wh: f64,
    pub delivered_ah: f64,
    pub generated_j: f64,
    pub lost_j: f64,
    pub peak_c: f64,
    pub max_sag_v: f64,
    pub plating_risk: bool,
    pub stop: StopReason,
}

/// Backward Euler on spherical shells, distance normalized by radius. The
/// r² face fluxes cancel pairwise. The only source is the imposed outer flux
/// giving exactly delta_mean change in volume-weighted stoichiometry.
fn diffuse(x: &mut [f64; N], delta_mean: f64, d_over_r2: f64, dt: f64) -> f64 {
    let n = N as f64;
    let scale = 3. * n * n * d_over_r2 * dt;
    let mut upper = [0.; N];
    for i in 0..N {
        let r = i as f64;
        let volume = (r + 1.).powi(3) - r.powi(3);
        let left = scale * r * r;
        let right = if i + 1 == N {
            0.
        } else {
            scale * (r + 1.).powi(2)
        };
        let mut diag = volume + left + right;
        let mut rhs = volume * x[i];
        if i > 0 {
            diag += left * upper[i - 1];
            rhs += left * x[i - 1];
        }
        if i + 1 == N {
            rhs += delta_mean * n.powi(3);
        }
        upper[i] = -right / diag;
        x[i] = rhs / diag;
    }
    for i in (0..N - 1).rev() {
        x[i] -= upper[i] * x[i + 1];
    }
    // Neumann boundary, linear reconstruction across the last half shell.
    x[N - 1] + delta_mean / (6. * n * d_over_r2 * dt)
}

pub(super) fn aging_factor(temp_c: f64) -> f64 {
    (23000. / R * (T_REF.recip() - (temp_c + 273.15).recip())).exp()
}

pub fn simulate_discharge(
    cell: CellChemistry,
    rate_c: f64,
    op: OperatingPoint,
) -> Result<DischargeReport, &'static str> {
    if !(0.5..=5.).contains(&rate_c) {
        return Err("discharge rate outside 0.5–5 C");
    }
    simulate_profile(
        cell,
        &[LoadStep {
            c_rate: rate_c,
            duration_s: 3600. / rate_c,
        }],
        op,
    )
}

/// Reduced SPMe. Effective particle transport, symmetric Butler–Volmer
/// kinetics and one electrolyte concentration mode in series with two RC
/// branches. Stop at the first limit, including on charge pulses.
pub fn simulate_profile(
    cell: CellChemistry,
    profile: &[LoadStep],
    op: OperatingPoint,
) -> Result<DischargeReport, &'static str> {
    if !(0.0..=1.).contains(&op.initial_soc)
        || !(-40.0..=80.).contains(&op.ambient_c)
        || !(-40.0..=80.).contains(&op.aging_temp_c)
        || !(0.01..=5.).contains(&op.step_s)
        || !(0.0..=36500.).contains(&op.calendar_days)
        || !(0.0..=10.).contains(&op.cooling_w_k)
        || profile.is_empty()
        || profile.iter().any(|s| {
            !(-5.0..=5.).contains(&s.c_rate) || !(s.duration_s > 0. && s.duration_s.is_finite())
        })
        || profile
            .iter()
            .map(|s| (s.duration_s / op.step_s).ceil())
            .sum::<f64>()
            > 1e6
    {
        return Err("invalid operating point or profile outside integration limits");
    }
    let p = cell.properties();
    let cycle_fade = if cell.is_lfp() { 0.08 } else { 0.15 };
    let fade = aging_factor(op.aging_temp_c)
        * (0.025 * (op.calendar_days / 365.).sqrt()
            + cycle_fade * (op.cycles as f64 / 1000.).sqrt());
    if fade >= 0.5 {
        return Err("capacity loss outside model range");
    }
    let capacity = p.capacity_ah * (1. - fade);
    let mut out = DischargeReport {
        samples: Vec::new(),
        available_ah: capacity,
        capacity_fade: fade,
        delivered_wh: 0.,
        delivered_ah: 0.,
        generated_j: 0.,
        lost_j: 0.,
        peak_c: op.ambient_c,
        max_sag_v: 0.,
        plating_risk: false,
        stop: StopReason::ProfileEnd,
    };
    let mut t = 0.;
    let mut temp = op.ambient_c;
    let mut soc = op.initial_soc;
    let mut neg = [0.0279 + 0.8735 * soc; N];
    let mut pos = [0.9084 - 0.6423 * soc; N];
    let mut rc = [0.; 2];
    let mut salt = 0.;
    'steps: for step in profile {
        let current = step.c_rate * p.capacity_ah;
        let mut remaining = step.duration_s;
        while remaining > 1e-10 {
            let mut dt = remaining.min(op.step_s);
            if current != 0. {
                let fraction = if current > 0. { soc } else { 1. - soc };
                dt = dt.min(fraction * capacity * 3600. / current.abs());
                if dt < 1e-10 {
                    out.stop = StopReason::ChargeLimit;
                    break 'steps;
                }
            }
            let tk = temp + 273.15;
            let rt_f = R * tk / FARADAY;
            let inv_t = (T_REF.recip() - tk.recip()) / R;
            let mobility = (20000. * inv_t).exp();
            let ds = -current * dt / (3600. * capacity);
            let xn = diffuse(&mut neg, 0.8735 * ds, mobility / p.diffusion_time_s[0], dt);
            let xp = diffuse(&mut pos, -0.6423 * ds, mobility / p.diffusion_time_s[1], dt);
            if !(0.0..=1.).contains(&xn) || !(0.0..=1.).contains(&xp) {
                out.stop = StopReason::SurfaceLimit;
                break 'steps;
            }
            let sn = (xn - 0.0279) / 0.8735;
            let sp = (0.9084 - xp) / 0.6423;
            soc = (soc + ds).clamp(0., 1.);

            // Salt imbalance relative to mean, with transference number 0.38.
            salt +=
                (0.085 * step.c_rate / mobility.sqrt() - salt) * (-(-dt * mobility / 45.).exp_m1());
            let gradient = salt.clamp(-0.95, 0.95);
            let electrolyte = 2. * rt_f * 0.62 * ((1. + gradient) / (1. - gradient)).ln();
            // Exchange-current activation energies measured by Chen et al.
            // (Fig. 16, doi:10.1149/1945-7111/ab9050), used as proxies
            // for non-NMC cells. Transport uses its own temperature law.
            let bv = |x: f64, c_rel: f64, exchange_c: f64, ea: f64| {
                let exchange = exchange_c
                    * p.capacity_ah
                    * (ea * inv_t).exp()
                    * (4. * x * (1. - x) * c_rel).max(1e-6).sqrt();
                2. * rt_f * (current / (2. * exchange)).asinh()
            };
            let eta_neg = bv(xn, 1. + gradient, p.exchange_rate_c[0], 35000.);
            let kinetic = eta_neg + bv(xp, 1. - gradient, p.exchange_rate_c[1], 17800.);
            let r0 = cell.r0_ohm(soc, temp) * (1. + 1.8 * fade);
            for (v, (fraction, tau)) in rc.iter_mut().zip([(0.24, 8.), (0.35, 110.)]) {
                *v += (current * r0 * fraction - *v) * (-(-dt / tau).exp_m1());
            }
            let ocv = cell.ocv_v(soc, temp);
            let terminal = cell.surface_ocv(sn, sp, temp)
                - current * r0
                - rc[0]
                - rc[1]
                - kinetic
                - electrolyte;
            let plating = current < 0. && anode_v(sn) + eta_neg + 0.5 * electrolyte <= 0.;
            let irreversible = current * (ocv - terminal);
            let reversible = -current * tk * cell.dudt_v_k(soc);
            let heat = irreversible + reversible;
            let loss = op.cooling_w_k * (temp - op.ambient_c);
            let start_c = temp;
            temp += dt * (heat - loss) / (p.mass_kg * p.cp_j_kg_k);
            remaining -= dt;
            t += dt;
            out.delivered_ah += current * dt / 3600.;
            out.delivered_wh += current * terminal * dt / 3600.;
            out.generated_j += heat * dt;
            out.lost_j += loss * dt;
            out.peak_c = out.peak_c.max(temp);
            out.max_sag_v = out.max_sag_v.max(ocv - terminal);
            out.plating_risk |= plating;
            out.samples.push(BatterySample {
                time_s: t,
                soc,
                current_a: current,
                ocv_v: ocv,
                terminal_v: terminal,
                polarization_v: rc,
                electrolyte_v: electrolyte,
                kinetic_v: kinetic,
                surface_mol_m3: [
                    xn * p.max_concentration_mol_m3[0],
                    xp * p.max_concentration_mol_m3[1],
                ],
                start_c,
                temp_c: temp,
                irreversible_w: irreversible,
                reversible_w: reversible,
                heat_w: heat,
                loss_w: loss,
                plating_risk: plating,
            });
            out.stop = if temp >= 90. {
                StopReason::OverTemperature
            } else if (current > 0. && terminal <= p.cutoff_v)
                || (current < 0. && terminal >= p.charge_limit_v)
            {
                StopReason::VoltageLimit
            } else if salt.abs() >= 0.95 {
                StopReason::SurfaceLimit
            } else {
                continue;
            };
            break 'steps;
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn flux_conservation() {
        let mut x = [0.6; N];
        for _ in 0..80 {
            diffuse(&mut x, -0.001, 0.001, 1.);
        }
        let mean = x
            .iter()
            .enumerate()
            .map(|(i, x)| x * ((i + 1).pow(3) - i.pow(3)) as f64)
            .sum::<f64>()
            / (N as f64).powi(3);
        assert!((mean - 0.52).abs() < 1e-12 && x[0] > x[N - 1]);
    }
}
