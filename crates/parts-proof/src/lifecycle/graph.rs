//! Six alternative sets of prerequisites per item. The union can contain
//! cycles (two boxes obstruct one another in opposite directions). Only the
//! selected extraction paths form a precedence DAG.
use super::Item;
use parts_geom::{Aabb, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashSet};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Direction {
    PosX,
    NegX,
    PosY,
    NegY,
    PosZ,
    NegZ,
}

const AXES: [Direction; 6] = [
    Direction::PosX,
    Direction::NegX,
    Direction::PosY,
    Direction::NegY,
    Direction::PosZ,
    Direction::NegZ,
];

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ExtractionPath {
    pub part: String,
    /// Absent for an unplaced purchase line.
    pub direction: Option<Direction>,
    pub blockers: Vec<String>,
    pub fasteners: Vec<String>,
}

pub(super) struct Route {
    pub direction: Option<Direction>,
    pub required: BTreeSet<usize>,
}

pub(super) struct Node {
    pub routes: Vec<Route>,
    pub seconds: u64,
    pub fixed: bool,
}

// Sweep the outer face to infinity. Ignore tangency on the other two axes.
// Test individual obstacle triangle bounds where available, so that a hollow
// enclosure's aggregate box need not seal its entire open face.
fn blocks(moving: Aabb, obstacle: Aabb, dir: usize) -> bool {
    let axis = dir / 2;
    let lo = moving.min.to_array();
    let hi = moving.max.to_array();
    let min = obstacle.min.to_array();
    let max = obstacle.max.to_array();
    let forward = if dir.is_multiple_of(2) {
        max[axis] > hi[axis]
    } else {
        min[axis] < lo[axis]
    };
    forward && (0..3).all(|a| a == axis || (min[a] < hi[a] && max[a] > lo[a]))
}

pub(super) fn triangles(mesh: &SceneMesh) -> BTreeMap<u32, Vec<Aabb>> {
    let mut result = BTreeMap::<_, Vec<_>>::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let mut bounds = Aabb::EMPTY;
        let mut id = None;
        for index in tri {
            let Some(v) = mesh.vertices.get(*index as usize) else {
                break;
            };
            id = Some(v.part_id);
            let [x, y, z] = v.pos;
            bounds.include_point(Vec3::new(x, y, z));
        }
        if let Some(id) = id {
            result.entry(id).or_default().push(bounds);
        }
    }
    result
}

pub(super) fn routes(
    items: &[Item<'_>],
    i: usize,
    triangles: &BTreeMap<u32, Vec<Aabb>>,
    locks: &[BTreeSet<usize>],
    paths: &mut Vec<ExtractionPath>,
) -> Vec<Route> {
    let item = &items[i];
    let count = if item.part.is_some() { 6 } else { 1 };
    (0..count)
        .map(|d| {
            let direction = item.part.map(|_| AXES[d]);
            let mut required = locks[i].clone();
            let mut blockers = Vec::new();
            if let Some(p) = item.part {
                for (j, other) in items.iter().enumerate() {
                    let Some(q) = other.part else { continue };
                    // The threaded seat / latch pocket is released in this step.
                    if i == j || locks[j].contains(&i) || !blocks(p.bounds, q.bounds, d) {
                        continue;
                    }
                    if triangles
                        .get(&q.part_id)
                        .is_some_and(|faces| !faces.iter().any(|b| blocks(p.bounds, *b, d)))
                    {
                        continue;
                    }
                    required.insert(j);
                    blockers.push(other.name.clone());
                }
            }
            paths.push(ExtractionPath {
                part: item.name.clone(),
                direction,
                blockers,
                fasteners: locks[i].iter().map(|&j| items[j].name.clone()).collect(),
            });
            Route {
                direction,
                required,
            }
        })
        .collect()
}

type Removal = (usize, usize); // part and selected route

/// Dijkstra over sets of required removals. Node weights are positive times.
/// Shared prerequisites cost once. Peeling any available part is safe because
/// removal can only open routes. When peeling stalls, the first remaining
/// member of any feasible plan must take a route with no other stalled member
/// in its way. Branch on every such route's missing prerequisites.
pub(super) fn shortest(
    nodes: &[Node],
    targets: BTreeSet<usize>,
) -> Result<Vec<Removal>, &'static str> {
    let mut queue = BinaryHeap::new();
    let mut visited = HashSet::new();
    queue.push(Reverse((0_u64, targets)));
    while let Some(Reverse((seconds, required))) = queue.pop() {
        let mut stalled = required.clone();
        let mut plan = Vec::new();
        loop {
            let mut progress = false;
            for &i in &required {
                if !stalled.contains(&i) || nodes[i].fixed {
                    continue;
                }
                if let Some(r) = nodes[i].routes.iter().position(|r| {
                    r.required.is_subset(&required) && r.required.is_disjoint(&stalled)
                }) {
                    plan.push((i, r));
                    stalled.remove(&i);
                    progress = true;
                }
            }
            if !progress {
                break;
            }
        }
        if stalled.is_empty() {
            return Ok(plan);
        }
        if stalled.iter().any(|&i| nodes[i].fixed) {
            continue;
        }
        for &i in &stalled {
            for route in &nodes[i].routes {
                if !route.required.is_disjoint(&stalled)
                    || route.required.iter().any(|&j| nodes[j].fixed)
                {
                    continue;
                }
                let mut next = required.clone();
                next.extend(&route.required);
                if visited.insert(next.clone()) {
                    if visited.len() > 100_000 {
                        return Err("Disassembly search exceeded 100000 candidate sets");
                    }
                    let extra: u64 = next.difference(&required).map(|&j| nodes[j].seconds).sum();
                    queue.push(Reverse((seconds + extra, next)));
                }
            }
        }
    }
    Err("No feasible cardinal extraction sequence for the selected targets")
}
