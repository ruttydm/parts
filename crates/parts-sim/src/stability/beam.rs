//! Plane Euler–Bernoulli frames with prescribed axial prestress.
use super::{BucklingMatrices, eigen::MAX_DOF, positive};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BoundaryCondition {
    #[default]
    PinnedPinned,
    FixedFree,
    FixedPinned,
    FixedFixed,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FrameNode {
    pub xy_mm: [f64; 2],
    /// Global x, y and rotation about z.
    pub fixed: [bool; 3],
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FrameMember {
    pub nodes: [usize; 2],
    pub e_mpa: f64,
    pub area_mm2: f64,
    pub inertia_mm4: f64,
    /// Reference axial force, positive in compression. Tension stabilizes.
    pub compression_n: f64,
}

pub fn assemble_frame(
    nodes: &[FrameNode],
    members: &[FrameMember],
) -> Result<BucklingMatrices, &'static str> {
    if nodes.len() > MAX_DOF || nodes.is_empty() || members.is_empty() {
        return Err("Invalid frame size");
    }
    let mut free_dofs = Vec::new();
    let mut index = vec![None; 3 * nodes.len()];
    for (i, node) in nodes.iter().enumerate() {
        for (j, &fixed) in node.fixed.iter().enumerate() {
            if !fixed {
                index[3 * i + j] = Some(free_dofs.len());
                free_dofs.push(3 * i + j);
            }
        }
    }
    let n = free_dofs.len();
    if !(1..=MAX_DOF).contains(&n) {
        return Err("Expected 1 to 384 free frame DOFs");
    }
    let mut elastic = vec![vec![0.; n]; n];
    let mut geometric = elastic.clone();
    for m in members {
        let [a, b] = m.nodes;
        if a >= nodes.len() || b >= nodes.len() {
            return Err("Missing frame node");
        }
        let [x, y] = nodes[a].xy_mm;
        let dx = nodes[b].xy_mm[0] - x;
        let dy = nodes[b].xy_mm[1] - y;
        let l = dx.hypot(dy);
        if !positive(&[m.e_mpa, m.area_mm2, m.inertia_mm4, l]) || !m.compression_n.is_finite() {
            return Err("Invalid member properties");
        }
        let (c, s) = (dx / l, dy / l);
        let l2 = l * l;
        let k = [
            [12., 6. * l, -12., 6. * l],
            [6. * l, 4. * l2, -6. * l, 2. * l2],
            [-12., -6. * l, 12., -6. * l],
            [6. * l, 2. * l2, -6. * l, 4. * l2],
        ];
        // Integral of Hermite shape function slope products, times 30L.
        let g = [
            [36., 3. * l, -36., 3. * l],
            [3. * l, 4. * l2, -3. * l, -l2],
            [-36., -3. * l, 36., -3. * l],
            [3. * l, -l2, -3. * l, 4. * l2],
        ];
        // Each global coordinate contributes to one transverse coordinate
        // and to the relative axial extension.
        let transform = [
            (3 * a, 0, -s, -c),
            (3 * a + 1, 0, c, -s),
            (3 * a + 2, 1, 1., 0.),
            (3 * b, 2, -s, c),
            (3 * b + 1, 2, c, s),
            (3 * b + 2, 3, 1., 0.),
        ];
        for (i, p, u, v) in transform {
            let Some(r) = index[i] else { continue };
            for (j, q, w, z) in transform {
                let Some(t) = index[j] else { continue };
                elastic[r][t] +=
                    m.e_mpa / l * (v * z * m.area_mm2 + u * w * m.inertia_mm4 / l2 * k[p][q]);
                geometric[r][t] -= m.compression_n / (30. * l) * u * w * g[p][q];
            }
        }
    }
    Ok(BucklingMatrices {
        elastic,
        geometric,
        free_dofs,
    })
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ColumnSpec {
    pub length_mm: f64,
    pub e_mpa: f64,
    pub inertia_mm4: f64,
    pub compression_n: f64,
    pub elements: usize,
    pub boundary: BoundaryCondition,
}

impl ColumnSpec {
    /// Straight horizontal member. Axial DOFs decouple and are eliminated.
    /// Full DOF numbers 3i+1, 3i+2 denote deflection and slope at station i.
    pub fn assemble(&self) -> Result<BucklingMatrices, &'static str> {
        use BoundaryCondition::*;
        let n = self.elements;
        if !(2..=MAX_DOF / 2).contains(&n) || !positive(&[self.length_mm, self.compression_n]) {
            return Err("Expected 2 to 192 elements and positive length and compression");
        }
        let nodes: Vec<_> = (0..=n)
            .map(|i| FrameNode {
                xy_mm: [self.length_mm * i as f64 / n as f64, 0.],
                fixed: [
                    true,
                    i == 0 || (i == n && self.boundary != FixedFree),
                    (i == 0 && self.boundary != PinnedPinned)
                        || (i == n && self.boundary == FixedFixed),
                ],
            })
            .collect();
        let members: Vec<_> = (0..n)
            .map(|i| FrameMember {
                nodes: [i, i + 1],
                e_mpa: self.e_mpa,
                area_mm2: 1.,
                inertia_mm4: self.inertia_mm4,
                compression_n: self.compression_n,
            })
            .collect();
        assemble_frame(&nodes, &members)
    }
}
