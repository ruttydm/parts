//! Conforming planar cap triangulation. Extrude only the uncancelled edges,
//! so neither internal walls nor coincident solids survive at tile seams.
use super::{AuxeticKind, AuxeticSpec, surface::Surface};
use crate::{SceneMesh, Vec3};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, TAU};

#[derive(Default)]
struct Cap {
    xy: Vec<[f64; 2]>,
    triangles: Vec<[u32; 3]>,
}

impl Cap {
    fn point(&mut self, p: [f64; 2]) -> u32 {
        self.xy.push(p);
        (self.xy.len() - 1) as u32
    }

    fn ligament(&mut self, [right, left]: [u32; 2], [other_right, other_left]: [u32; 2]) {
        self.triangles
            .extend([[right, other_left, other_right], [right, other_right, left]]);
    }

    fn extrude(self, s: &AuxeticSpec) -> Result<SceneMesh, String> {
        let mut surface = Surface::default();
        for z in [0., s.depth_mm] {
            surface.points.extend(
                self.xy
                    .iter()
                    .map(|&[x, y]| Vec3::new(x as f32, y as f32, z as f32)),
            );
        }
        let n = self.xy.len() as u32;
        let mut boundary = BTreeSet::new();
        for [a, b, c] in self.triangles {
            let [p, q, r] = [a, b, c].map(|i| surface.points[i as usize]);
            if q.sub(p).cross(r.sub(p)).z <= 0. {
                return Err("#WALL! intersecting ligament ends".into());
            }
            surface.triangles.extend([[a, c, b], [a + n, b + n, c + n]]);
            for (u, v) in [(a, b), (b, c), (c, a)] {
                if !boundary.remove(&(v, u)) {
                    boundary.insert((u, v));
                }
            }
        }
        for (u, v) in boundary {
            surface.quad([u, v, v + n, u + n]);
        }
        surface.finish("cellular-pad", s.density_g_cm3)
    }
}

pub(super) fn mesh(s: &AuxeticSpec) -> Result<SceneMesh, String> {
    let mut cap = Cap::default();
    match s.kind {
        AuxeticKind::Honeycomb => honeycomb(s, &mut cap),
        AuxeticKind::AntiTetrachiral => chiral(s, &mut cap),
    }
    cap.extrude(s)
}

fn honeycomb(s: &AuxeticSpec, cap: &mut Cap) {
    // Integer keys index a vertical rib and its bottom/top endpoint.
    type Node = (i32, i32, i32);
    let mut graph: BTreeMap<Node, BTreeSet<Node>> = BTreeMap::new();
    for j in 0..s.cells[1] as i32 {
        for col in 0..s.cells[0] as i32 {
            let i = 2 * col + j % 2;
            let ring = [
                (i - 1, j, -1),
                (i, j - 1, 1),
                (i + 1, j, -1),
                (i + 1, j, 1),
                (i, j + 1, -1),
                (i - 1, j, 1),
            ];
            for k in 0..6 {
                let (a, b) = (ring[k], ring[(k + 1) % 6]);
                graph.entry(a).or_default().insert(b);
                graph.entry(b).or_default().insert(a);
            }
        }
    }
    let (sin, cos) = s.angle_deg.to_radians().sin_cos();
    let center = |(i, j, sign): Node| {
        [
            i as f64 * s.strut_length_mm * cos,
            j as f64 * (s.height_mm + s.strut_length_mm * sin) + sign as f64 * s.height_mm * 0.5,
        ]
    };
    let mut ends = BTreeMap::new();
    for (a, neighbors) in graph {
        let [x, y] = center(a);
        let mut spokes: Vec<_> = neighbors
            .into_iter()
            .map(|b| {
                let [u, v] = center(b);
                ((v - y).atan2(u - x), b)
            })
            .collect();
        spokes.sort_by(|a, b| a.0.total_cmp(&b.0));
        let n = spokes.len();
        // Intersect consecutive offset lines on their angle bisector.
        let corners: Vec<_> = (0..n)
            .map(|i| {
                let angle = spokes[i].0;
                let half = (spokes[(i + 1) % n].0 - angle).rem_euclid(TAU) * 0.5;
                let r = 0.5 * s.wall_thickness_mm / half.sin();
                cap.point([x + r * (angle + half).cos(), y + r * (angle + half).sin()])
            })
            .collect();
        if n == 3 {
            cap.triangles.push([corners[0], corners[1], corners[2]]);
        }
        for (i, (_, b)) in spokes.into_iter().enumerate() {
            let end = [corners[(i + n - 1) % n], corners[i]];
            if let Some(other) = ends.remove(&(b, a)) {
                cap.ligament(end, other);
            } else {
                ends.insert((a, b), end);
            }
        }
    }
}

fn chiral(s: &AuxeticSpec, cap: &mut Cap) {
    let [nx, ny] = s.cells;
    let r = s.hub_radius_mm;
    let alpha = ((r - s.wall_thickness_mm) / r).asin();
    let mut hubs = vec![];
    for j in 0..=ny {
        for i in 0..=nx {
            let x = i as f64 * s.strut_length_mm;
            let y = j as f64 * s.strut_length_mm;
            let center = cap.point([x, y]);
            let rim =
                |cap: &mut Cap, angle: f64| cap.point([x + r * angle.cos(), y + r * angle.sin()]);
            let start = if (i + j) % 2 == 0 { alpha } else { -FRAC_PI_2 };
            let mut ports = [[0; 2]; 4];
            for (k, port) in ports.iter_mut().enumerate() {
                let a = start + k as f64 * FRAC_PI_2;
                *port = [rim(cap, a), rim(cap, a + FRAC_PI_2 - alpha)];
            }
            for k in 0..4 {
                let [a, b] = ports[k];
                cap.triangles.push([center, a, b]);
                let mut last = b;
                for u in 1..=8 {
                    let next = if u == 8 {
                        ports[(k + 1) % 4][0]
                    } else {
                        rim(
                            cap,
                            start + (k + 1) as f64 * FRAC_PI_2 - alpha * (1. - u as f64 / 8.),
                        )
                    };
                    cap.triangles.push([center, last, next]);
                    last = next;
                }
            }
            hubs.push(ports);
        }
    }
    for j in 0..=ny {
        for i in 0..=nx {
            let k = j * (nx + 1) + i;
            if i < nx {
                cap.ligament(hubs[k][0], hubs[k + 1][2]);
            }
            if j < ny {
                cap.ligament(hubs[k][1], hubs[k + nx + 1][3]);
            }
        }
    }
}
