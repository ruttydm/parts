//! Complex-frequency-shifted convolutional PML. Each derivative has its
//! own memory (two per direction for each of the two curls).
use super::{EPS_0, ETA_0};

#[derive(Clone, Copy, Debug)]
pub struct Cpml {
    pub layers: usize,
    /// Target amplitude reflection at normal incidence.
    pub reflection: f64,
    pub order: f64,
    pub kappa_max: f64,
    /// Peak alpha as a fraction of sigma_max.
    pub alpha_fraction: f64,
}
impl Cpml {
    pub fn new(layers: usize) -> Self {
        Self {
            layers,
            reflection: 1e-7,
            order: 3.5,
            kappa_max: 3.,
            alpha_fraction: 0.025,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Boundary {
    Pec,
    Open(Cpml),
}

#[derive(Clone, Copy)]
pub(super) struct Stretch {
    inv: f64,
    b: f64,
    a: f64,
}
impl Stretch {
    // At H locations use the matched magnetic profile sigma_m/mu = sigma_e/eps.
    // The returned coefficients already include the finite difference spacing.
    pub fn at(q: f64, n: usize, dx: f64, dt: f64, faces: [Boundary; 2]) -> Self {
        for (face, distance) in faces.into_iter().zip([q, n as f64 - q]) {
            if let Boundary::Open(p) = face {
                let depth = 1. - distance / p.layers as f64;
                if depth <= 0. {
                    continue;
                }
                let sigma_max =
                    -(p.order + 1.) * p.reflection.ln() / (2. * ETA_0 * p.layers as f64 * dx);
                let grading = depth.powf(p.order);
                let sigma = sigma_max * grading;
                let kappa = 1. + (p.kappa_max - 1.) * grading;
                let alpha = sigma_max * p.alpha_fraction * (1. - depth);
                let b = (-(sigma / kappa + alpha) * dt / EPS_0).exp();
                return Self {
                    inv: 1. / (kappa * dx),
                    b,
                    a: (b - 1.) * sigma / (kappa * (sigma + kappa * alpha) * dx),
                };
            }
        }
        Self {
            inv: 1. / dx,
            b: 0.,
            a: 0.,
        }
    }
    #[inline]
    pub fn diff(self, raw: f64, psi: &mut f64) -> f64 {
        *psi = self.b * *psi + self.a * raw;
        self.inv * raw + *psi
    }
}
