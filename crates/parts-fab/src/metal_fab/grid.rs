//! Cell-centred, padded solid union. Lengths are mm, X is stride one.
use parts_geom::{MeshBvh, Vec3};

pub(super) struct Grid {
    pub dims: [usize; 3],
    pub step: f32,
    pub solid: Vec<bool>,
    origin: Vec3,
}

impl Grid {
    pub fn new(tree: &MeshBvh, step: f32) -> Result<Self, &'static str> {
        if !step.is_finite() || step <= 0. {
            return Err("voxel pitch must be positive");
        }
        let bounds = tree.bounds();
        let pad = (1.5 / step).ceil() + 1.;
        let dims = bounds
            .size()
            .to_array()
            .map(|d| ((d / step).ceil() + 2. * pad) as usize);
        let Some(count @ 1..=8_000_000) = dims.into_iter().try_fold(1usize, usize::checked_mul)
        else {
            return Err("invalid or oversized grid (limit 8M cells), increase pitch or split part");
        };
        let mut grid = Self {
            dims,
            step,
            solid: vec![false; count],
            origin: bounds
                .min
                .sub(Vec3::new(1., 1., 1.).scale((pad - 0.5) * step)),
        };
        // One Z scan per column. A sub-cell offset avoids triangulation diagonals.
        // Pair intersections by part so overlapping bodies combine by union.
        let stride = dims[0] * dims[1];
        for i in 0..stride {
            let from = grid
                .point(i)
                .add(Vec3::new(0.00031, 0.00073, 0.).scale(step));
            let mut hits = tree.ray_hits_all(from, Vec3::Z, 0., f32::INFINITY);
            hits.sort_unstable_by(|a, b| a.part_id.cmp(&b.part_id).then(a.t.total_cmp(&b.t)));
            hits.dedup_by(|a, b| a.part_id == b.part_id && (a.t - b.t).abs() < 1e-5);
            for part in hits.chunk_by(|a, b| a.part_id == b.part_id) {
                if !part.len().is_multiple_of(2) {
                    // Tangency or intersecting shared edges. Retry this column with
                    // the geometry kernel's independent skew-ray parity votes.
                    for k in (i..count).step_by(stride) {
                        grid.solid[k] = tree.point_inside(grid.point(k));
                    }
                    break;
                }
                for pair in part.as_chunks::<2>().0 {
                    let lo = (pair[0].t / step).ceil() as usize;
                    let hi = (pair[1].t / step).ceil() as usize;
                    for z in lo..hi.min(dims[2]) {
                        grid.solid[i + stride * z] = true;
                    }
                }
            }
        }
        if !grid.solid.contains(&true) {
            return Err("no resolved solid voxels, reduce pitch");
        }
        Ok(grid)
    }

    pub fn strides(&self) -> [usize; 3] {
        [1, self.dims[0], self.dims[0] * self.dims[1]]
    }

    pub fn point(&self, i: usize) -> Vec3 {
        let [nx, ny, _] = self.dims;
        self.origin.add(
            Vec3::new((i % nx) as f32, (i / nx % ny) as f32, (i / nx / ny) as f32).scale(self.step),
        )
    }

    pub fn nearest(&self, p: Vec3) -> Option<usize> {
        let coords = p.sub(self.origin).scale(1. / self.step).to_array();
        let mut i = 0;
        for ((x, n), s) in coords.into_iter().zip(self.dims).zip(self.strides()) {
            if !(0.0..n as f32).contains(&x.round()) {
                return None;
            }
            i += x.round() as usize * s;
        }
        Some(i)
    }

    pub fn neighbors(&self, i: usize) -> impl Iterator<Item = usize> {
        self.strides()
            .into_iter()
            .zip(self.dims)
            .flat_map(move |(s, n)| {
                let x = i / s % n;
                [(x > 0).then(|| i - s), (x + 1 < n).then_some(i + s)]
                    .into_iter()
                    .flatten()
            })
    }

    // Exact squared Euclidean distance to the nearest target cell centre.
    // Successive 1D lower envelopes of parabolas cost O(N) per axis.
    fn edt(&self, target: bool) -> Vec<f32> {
        let mut field: Vec<_> = self
            .solid
            .iter()
            .map(|&s| if s == target { 0. } else { f32::INFINITY })
            .collect();
        let mut hull: Vec<(usize, f32, f64)> = Vec::new();
        for (stride, n) in self.strides().into_iter().zip(self.dims) {
            for block in field.chunks_exact_mut(stride * n) {
                for off in 0..stride {
                    hull.clear();
                    for i in 0..n {
                        let value = block[off + i * stride];
                        if !value.is_finite() {
                            continue;
                        }
                        let mut start = f64::NEG_INFINITY;
                        while let Some(&(j, prev, left)) = hull.last() {
                            let cross = ((value as f64 - prev as f64) / (i - j) as f64
                                + (i + j) as f64)
                                * 0.5;
                            if cross > left {
                                start = cross;
                                break;
                            }
                            hull.pop();
                        }
                        hull.push((i, value, start));
                    }
                    if hull.is_empty() {
                        continue;
                    }
                    let mut k = 0;
                    for i in 0..n {
                        while k + 1 < hull.len() && hull[k + 1].2 <= i as f64 {
                            k += 1;
                        }
                        let (j, v, _) = hull[k];
                        block[off + i * stride] = v + (i.abs_diff(j) as f32).powi(2);
                    }
                }
            }
        }
        field
    }

    /// Positive in metal. Half-cell correction puts a planar interface
    /// between the opposite-phase centres (diagonal boundaries approximate).
    pub fn signed_distance(&self) -> Vec<f32> {
        let mut d = self.edt(false);
        for (inside, outside) in d.iter_mut().zip(self.edt(true)) {
            *inside = if outside == 0. {
                inside.sqrt() - 0.5
            } else {
                0.5 - outside.sqrt()
            } * self.step;
        }
        d
    }
}
