//! Periodic Euler–Bernoulli frames. Each node represents a whole orbit of
//! translated copies. Rigid offsets carry disk rotation to ligament ends.
use super::auxetic::{AuxeticKind, AuxeticSpec};

struct Member {
    nodes: [usize; 2],
    span: [f64; 2],
    arms: [[f64; 2]; 2],
}

impl Member {
    /// Axial elongation, transverse deflection relative to mean end
    /// rotation, and relative end rotation (diagonal beam energy basis).
    fn strains(&self, q: &[f64]) -> [f64; 3] {
        let [a, b] = self.nodes;
        let rotation = |i: usize| q[2 + 3 * i];
        let displacement = |i: usize, [x, y]: [f64; 2]| {
            [
                q.get(3 + 3 * i).copied().unwrap_or(0.) - rotation(i) * y,
                q.get(4 + 3 * i).copied().unwrap_or(0.) + rotation(i) * x,
            ]
        };
        let [start, end] = self.arms;
        let [ax, ay] = displacement(a, start);
        let [bx, by] = displacement(b, end);
        let [dx, dy] = self.span;
        let (u, v) = (bx - ax + q[0] * dx, by - ay + q[1] * dy);
        let (x, y) = (dx + end[0] - start[0], dy + end[1] - start[1]);
        let l = x.hypot(y);
        [
            (u * x + v * y) / l,
            (v * x - u * y) / l - l * 0.5 * (rotation(a) + rotation(b)),
            rotation(b) - rotation(a),
        ]
    }

    fn length(&self) -> f64 {
        let [a, b] = self.arms;
        (self.span[0] + b[0] - a[0]).hypot(self.span[1] + b[1] - a[1])
    }
}

/// Apply unit macroscopic x stress, zero y stress. Reflection symmetry
/// suppresses macroscopic shear. Pin only the last node's two translations.
pub(super) fn solve(s: &AuxeticSpec) -> Result<(f64, f64), String> {
    let mut members = vec![];
    let l = s.strut_length_mm;
    let (nodes, area) = match s.kind {
        AuxeticKind::Honeycomb => {
            let (sin, cos) = s.angle_deg.to_radians().sin_cos();
            for span in [[0., s.height_mm], [l * cos, -l * sin], [-l * cos, -l * sin]] {
                members.push(Member {
                    nodes: [0, 1],
                    span,
                    arms: [[0.; 2]; 2],
                });
            }
            (2, 2. * l * cos * (s.height_mm + l * sin))
        }
        AuxeticKind::AntiTetrachiral => {
            let (offset, reach) = s.hub();
            for i in 0..4 {
                let r = if i == 0 || i == 3 { offset } else { -offset };
                members.push(Member {
                    nodes: [i, i ^ 1],
                    span: [l, 0.],
                    arms: [[reach, r], [-reach, r]],
                });
                members.push(Member {
                    nodes: [i, i ^ 2],
                    span: [0., l],
                    arms: [[-r, reach], [-r, -reach]],
                });
            }
            (4, 4. * l * l)
        }
    };
    let n = 3 * nodes;
    let mut k = vec![vec![0.; n]; n];
    let ea = s.youngs_modulus_mpa * s.wall_thickness_mm * s.depth_mm;
    let ei = ea * s.wall_thickness_mm.powi(2) / 12.;
    for member in members {
        let length = member.length();
        let stiffness = [ea / length, 12. * ei / length.powi(3), ei / length];
        let basis: Vec<_> = (0..n)
            .map(|i| {
                let mut q = vec![0.; n];
                q[i] = 1.;
                member.strains(&q)
            })
            .collect();
        for (i, u) in basis.iter().enumerate() {
            for (j, v) in basis.iter().enumerate() {
                for d in 0..3 {
                    k[i][j] += u[d] * stiffness[d] * v[d];
                }
            }
        }
    }
    // Cholesky factorization, then solve K q = [V, 0, ...].
    let mut q = vec![0.; n];
    q[0] = area * s.depth_mm;
    for i in 0..n {
        for j in 0..=i {
            let v = k[i][j] - (0..j).map(|d| k[i][d] * k[j][d]).sum::<f64>();
            if i == j {
                if !v.is_finite() || v <= 0. {
                    return Err("#APPROX! singular periodic frame".into());
                }
                k[i][i] = v.sqrt();
            } else {
                k[i][j] = v / k[j][j];
            }
        }
        q[i] = (q[i] - (0..i).map(|d| k[i][d] * q[d]).sum::<f64>()) / k[i][i];
    }
    for i in (0..n).rev() {
        q[i] = (q[i] - ((i + 1)..n).map(|d| k[d][i] * q[d]).sum::<f64>()) / k[i][i];
    }
    Ok((-q[1] / q[0], 1. / q[0]))
}
