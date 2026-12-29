//! Calorically perfect gases. All velocities and specific energies use SI units.
use serde::{Deserialize, Serialize};
use std::ops::{Add, Mul, Sub};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Gas {
    pub gamma: f64,
    /// Specific gas constant, J/(kg K).
    pub r: f64,
}

impl Gas {
    pub const AIR: Self = Self {
        gamma: 1.4,
        r: 287.05,
    };
    /// Representative combustion products. Override R for a known mixture.
    pub const EXHAUST: Self = Self {
        gamma: 1.22,
        r: 355.0,
    };
    pub const XENON: Self = Self {
        gamma: 1.667,
        r: 63.33,
    };

    pub(crate) fn valid(self) -> bool {
        self.gamma.is_finite() && self.gamma > 1.0 && self.r.is_finite() && self.r > 0.0
    }

    pub fn state(self, rho: f64, u: f64, v: f64, p: f64) -> State {
        State {
            rho,
            mx: rho * u,
            my: rho * v,
            energy: p / (self.gamma - 1.) + 0.5 * rho * (u * u + v * v),
        }
    }

    pub fn isentropic(self, p0: f64, t0: f64, mach: f64) -> State {
        let factor = 1. + 0.5 * (self.gamma - 1.) * mach * mach;
        let t = t0 / factor;
        let p = p0 * factor.powf(-self.gamma / (self.gamma - 1.));
        self.state(
            p / (self.r * t),
            mach * (self.gamma * self.r * t).sqrt(),
            0.,
            p,
        )
    }
}

/// Conservative densities, also used component-wise for fluxes and residuals.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct State {
    pub rho: f64,
    pub mx: f64,
    pub my: f64,
    pub energy: f64,
}

impl Add for State {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self {
            rho: self.rho + b.rho,
            mx: self.mx + b.mx,
            my: self.my + b.my,
            energy: self.energy + b.energy,
        }
    }
}
impl Sub for State {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        self + b * -1.
    }
}
impl Mul<f64> for State {
    type Output = Self;
    fn mul(self, b: f64) -> Self {
        Self {
            rho: self.rho * b,
            mx: self.mx * b,
            my: self.my * b,
            energy: self.energy * b,
        }
    }
}

impl State {
    pub fn u(self) -> f64 {
        self.mx / self.rho
    }
    pub fn v(self) -> f64 {
        self.my / self.rho
    }
    pub fn pressure(self, gas: Gas) -> f64 {
        (gas.gamma - 1.) * (self.energy - 0.5 * (self.mx * self.mx + self.my * self.my) / self.rho)
    }
    pub fn physical(self, gas: Gas) -> bool {
        let p = self.pressure(gas);
        self.rho > 0. && self.rho.is_finite() && p > 0. && p.is_finite()
    }
    pub fn temperature(self, gas: Gas) -> f64 {
        self.pressure(gas) / (self.rho * gas.r)
    }
    pub fn sound_speed(self, gas: Gas) -> f64 {
        (gas.gamma * self.pressure(gas) / self.rho).sqrt()
    }
    pub fn mach(self, gas: Gas) -> f64 {
        self.u().hypot(self.v()) / self.sound_speed(gas)
    }
    /// Returns (total pressure, total temperature).
    pub fn stagnation(self, gas: Gas) -> (f64, f64) {
        let factor = 1. + 0.5 * (gas.gamma - 1.) * self.mach(gas).powi(2);
        (
            self.pressure(gas) * factor.powf(gas.gamma / (gas.gamma - 1.)),
            self.temperature(gas) * factor,
        )
    }
    pub(crate) fn un(self, n: [f64; 2]) -> f64 {
        (self.mx * n[0] + self.my * n[1]) / self.rho
    }
    pub fn flux(self, gas: Gas, n: [f64; 2]) -> Self {
        let p = self.pressure(gas);
        let un = self.un(n);
        self * un
            + Self {
                rho: 0.,
                mx: p * n[0],
                my: p * n[1],
                energy: p * un,
            }
    }
}

/// Toro HLLC with PVRS pressure estimate and shock-speed corrections.
/// Both states must be physical and n a unit normal pointing from left to right.
/// Switch to the two-wave HLLE flux for inadmissible star regions (e.g. vacuum fans).
pub fn hllc_flux(l: State, r: State, gas: Gas, n: [f64; 2]) -> State {
    let (ul, ur) = (l.un(n), r.un(n));
    let (pl, pr) = (l.pressure(gas), r.pressure(gas));
    let (al, ar) = (l.sound_speed(gas), r.sound_speed(gas));
    let pv = (0.5 * (pl + pr) - 0.125 * (ur - ul) * (l.rho + r.rho) * (al + ar)).max(0.);
    let q = |p: f64| (1. + (gas.gamma + 1.) / (2. * gas.gamma) * (pv / p - 1.).max(0.)).sqrt();
    let sl = ul - al * q(pl);
    let sr = ur + ar * q(pr);
    let fl = l.flux(gas, n);
    let fr = r.flux(gas, n);
    if sl >= 0. && ur >= ar {
        return fl;
    }
    if sr <= 0. && ul <= -al {
        return fr;
    }
    let dl = l.rho * (sl - ul);
    let dr = r.rho * (sr - ur);
    let sm = (pr - pl + dl * ul - dr * ur) / (dl - dr);
    let ps = pl + dl * (sm - ul);
    if ps > 0. && sl < sm && sm < sr {
        if sl >= 0. {
            return fl;
        }
        if sr <= 0. {
            return fr;
        }
        let (u, f, s, un, p) = if sm >= 0. {
            (l, fl, sl, ul, pl)
        } else {
            (r, fr, sr, ur, pr)
        };
        let rho = u.rho * (s - un) / (s - sm);
        let star = State {
            rho,
            mx: rho * (u.u() + (sm - un) * n[0]),
            my: rho * (u.v() + (sm - un) * n[1]),
            energy: ((s - un) * u.energy - p * un + ps * sm) / (s - sm),
        };
        if star.physical(gas) {
            return f + (star - u) * s;
        }
    }
    let a = sl.min(ur - ar).min(0.);
    let b = sr.max(ul + al).max(0.);
    (fl * b - fr * a + (r - l) * (a * b)) * (1. / (b - a))
}
