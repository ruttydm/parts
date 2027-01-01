//! Spherical arc-length continuation of a symmetric two-bar (von Mises)
//! truss. Bars carry engineering strain and rotate through finite angles.
use super::positive;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ArchSpec {
    pub half_span_mm: f64,
    pub rise_mm: f64,
    /// Downward initial apex imperfection. The imperfect arch is stress free.
    pub w0_mm: f64,
    /// EA of each bar.
    pub axial_rigidity_n: f64,
    pub reference_load_n: f64,
    /// Metric ds² = du² + (load_scale_mm dλ)².
    pub load_scale_mm: f64,
    pub arc_length_mm: f64,
    pub steps: usize,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ArcLengthPoint {
    pub load_factor: f64,
    pub displacement_mm: f64,
    /// Determinant of the scalar equilibrium tangent in N/mm.
    pub tangent_det: f64,
}

impl ArchSpec {
    fn response(&self, u: f64) -> (f64, f64) {
        let h = self.rise_mm - self.w0_mm;
        let z = h - u;
        let a = self.half_span_mm;
        let l0 = a.hypot(h);
        let l = a.hypot(z);
        let ea2 = 2. * self.axial_rigidity_n;
        let force = ea2 * z * (h - u + h) * u / (l * l0 * (l + l0));
        let k = ea2 * (1. / l0 - a * a / l.powi(3));
        (force, k)
    }

    fn correct(
        &self,
        last: ArcLengthPoint,
        ds: f64,
        direction: [f64; 2],
    ) -> Option<ArcLengthPoint> {
        let scale = self.load_scale_mm;
        let slope = scale / self.reference_load_n;
        let t = last.tangent_det * slope;
        let sign = (direction[0] + t * direction[1]).signum();
        let mut du = sign * ds / t.hypot(1.);
        let mut dy = t * du;
        for _ in 0..20 {
            let displacement_mm = last.displacement_mm + du;
            let load_factor = last.load_factor + dy / scale;
            let (f, tangent_det) = self.response(displacement_mm);
            let residual = f * slope - load_factor * scale;
            let constraint = (du * du + dy * dy - ds * ds) * 0.5;
            if residual.abs() <= 1e-10 * ds && constraint.abs() <= 1e-10 * ds * ds {
                return (du * direction[0] + dy * direction[1] > 0. && tangent_det.is_finite())
                    .then_some(ArcLengthPoint {
                        displacement_mm,
                        load_factor,
                        tangent_det,
                    });
            }
            // Bordered Newton solve stays regular at zero tangent stiffness.
            let k = tangent_det * slope;
            let det = du + k * dy;
            if !det.is_finite() || det == 0. {
                return None;
            }
            let dx = -(dy * residual + constraint) / det;
            let dz = (du * residual - k * constraint) / det;
            du += dx;
            dy += dz;
        }
        None
    }

    /// Includes the origin. Failed steps are retried with a smaller radius.
    pub fn trace(&self) -> Result<Vec<ArcLengthPoint>, &'static str> {
        if !positive(&[
            self.half_span_mm,
            self.rise_mm,
            self.rise_mm - self.w0_mm,
            self.axial_rigidity_n,
            self.reference_load_n,
            self.load_scale_mm,
            self.arc_length_mm,
        ]) || !(1..=100_000).contains(&self.steps)
        {
            return Err("Invalid arch geometry, loading or step control");
        }
        let mut last = ArcLengthPoint {
            displacement_mm: 0.,
            load_factor: 0.,
            tangent_det: self.response(0.).1,
        };
        let mut result = vec![last];
        let mut direction = [1., 0.];
        let mut ds = self.arc_length_mm;
        for _ in 0..self.steps {
            let next = loop {
                if let Some(point) = self.correct(last, ds, direction) {
                    break point;
                }
                ds *= 0.5;
                if ds <= self.arc_length_mm / 4096. {
                    return Err("Arch continuation did not converge");
                }
            };
            direction = [
                next.displacement_mm - last.displacement_mm,
                (next.load_factor - last.load_factor) * self.load_scale_mm,
            ];
            result.push(next);
            last = next;
            ds = (ds * 1.25).min(self.arc_length_mm);
        }
        Ok(result)
    }
}
