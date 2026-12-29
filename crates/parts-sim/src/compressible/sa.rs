//! Fully turbulent Spalart-Allmaras (SA-noft2), constant molecular kinematic
//! viscosity. The transported variable is kinematic, without a density factor.
use super::{Gas, State};

const K2: f64 = 0.41 * 0.41;
const SIGMA: f64 = 2. / 3.;
const CB1: f64 = 0.1355;
const CB2: f64 = 0.622;
const CW1: f64 = CB1 / K2 + (1. + CB2) / SIGMA;

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Grad {
    pub u: [f64; 2],
    pub v: [f64; 2],
    pub t: [f64; 2],
    pub nu: [f64; 2],
}

/// Positive working variable, modified vorticity bounded below as in SA-noft2.
pub(super) fn source(grad: Grad, nu: f64, kin: f64, d: f64) -> f64 {
    let vort = (grad.v[0] - grad.u[1]).abs();
    let chi = nu / kin;
    let fv2 = 1. - chi / (1. + chi * fv1(chi));
    let rate = nu / (K2 * d * d);
    let st = (vort + rate * fv2).max(0.3 * vort).max(1e-30);
    let r = (rate / st).min(10.);
    let g = r + 0.3 * (r.powi(6) - r);
    let fw = g * (65. / (g.powi(6) + 64.)).powf(1. / 6.);
    CB1 * st * nu - CW1 * fw * (nu / d).powi(2)
        + CB2 / SIGMA * (grad.nu[0].powi(2) + grad.nu[1].powi(2))
}

fn fv1(chi: f64) -> f64 {
    let x = chi.powi(3);
    x / (x + 7.1_f64.powi(3))
}

#[derive(Clone, Copy, Default)]
pub(super) struct Sample {
    pub q: State,
    pub nu: f64,
    pub grad: Grad,
}

/// Correct the interpolated gradient along the centroid connector, preserving
/// tangential derivatives on a skewed mesh. At a wall the second point lies
/// on the face itself (zero velocity and working viscosity, adiabatic).
pub(super) fn viscous(
    a: Sample,
    b: Sample,
    offset: [f64; 2],
    n: [f64; 2],
    kin: f64,
    gas: Gas,
    wall: bool,
) -> (State, f64) {
    let dot = |v: [f64; 2], w: [f64; 2]| v[0] * w[0] + v[1] * w[1];
    let gradient = |l: [f64; 2], r: [f64; 2], diff: f64| {
        let avg = [0.5 * (l[0] + r[0]), 0.5 * (l[1] + r[1])];
        let correction = (diff - dot(avg, offset)) / dot(n, offset);
        [avg[0] + correction * n[0], avg[1] + correction * n[1]]
    };
    let du = gradient(a.grad.u, b.grad.u, b.q.u() - a.q.u());
    let dv = gradient(a.grad.v, b.grad.v, b.q.v() - a.q.v());
    let dt = gradient(
        a.grad.t,
        b.grad.t,
        b.q.temperature(gas) - a.q.temperature(gas),
    );
    let dn = gradient(a.grad.nu, b.grad.nu, b.nu - a.nu);
    let rho = (a.q.rho + b.q.rho) * 0.5;
    let nu = if wall { 0. } else { 0.5 * (a.nu + b.nu) };
    let eddy = nu * fv1(nu / kin);
    let mu = rho * (kin + eddy);
    let dil = 2. / 3. * (du[0] + dv[1]);
    let shear = du[1] + dv[0];
    let tx = mu * ((2. * du[0] - dil) * n[0] + shear * n[1]);
    let ty = mu * ((2. * dv[1] - dil) * n[1] + shear * n[0]);
    let cp = gas.r * gas.gamma / (gas.gamma - 1.);
    let energy = if wall {
        0.
    } else {
        0.5 * ((a.q.u() + b.q.u()) * tx + (a.q.v() + b.q.v()) * ty)
            + rho * cp * (kin / 0.72 + eddy / 0.9) * dot(dt, n)
    };
    (
        State {
            rho: 0.,
            mx: tx,
            my: ty,
            energy,
        },
        (kin + nu) * dot(dn, n) / SIGMA,
    )
}
