//! Span-wise integration. Split UV trim polygons at vertex abscissae and
//! intersections with horizontal knot lines. Between consecutive cuts every
//! retained vertical interval has affine endpoints (exact trapezoidal cells).
use super::{BezierElement, NurbsPatch, Shape, extraction, gauss_legendre};

type Edge = ([f64; 2], [f64; 2]);

fn edges(p: &NurbsPatch) -> impl Iterator<Item = Edge> + '_ {
    p.trims.iter().flat_map(|ring| {
        ring.iter()
            .copied()
            .zip(ring.iter().copied().cycle().skip(1))
    })
}

fn intervals(p: &NurbsPatch, d: usize, range: [f64; 2], uv: &[f64; 3]) -> Vec<[f64; 2]> {
    if p.trims.is_empty() || d > 1 {
        return vec![range];
    }
    let [a, b] = range;
    if d == 0 {
        let mut cuts = vec![a, b];
        for ([x, y], [u, v]) in edges(p) {
            if x > a && x < b {
                cuts.push(x);
            }
            for &k in &p.axes[1].knots {
                if y.min(v) < k && k < y.max(v) {
                    let t = x + (k - y) / (v - y) * (u - x);
                    if t > a && t < b {
                        cuts.push(t);
                    }
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        return cuts.windows(2).map(|w| [w[0], w[1]]).collect();
    }
    let mut hits = vec![];
    for ([x, y], [u, v]) in edges(p) {
        if (x > uv[0]) != (u > uv[0]) {
            hits.push(y + (v - y) * (uv[0] - x) / (u - x));
        }
    }
    hits.sort_by(f64::total_cmp);
    hits.as_chunks::<2>()
        .0
        .iter()
        .filter_map(|pair| {
            let lo = a.max(pair[0]);
            let hi = b.min(pair[1]);
            (hi > lo).then_some([lo, hi])
        })
        .collect()
}

struct Integrator<'a> {
    patch: &'a NurbsPatch,
    elements: Vec<Vec<BezierElement>>,
    rule: Vec<(f64, f64)>,
    face: Option<(usize, bool)>,
}
impl Integrator<'_> {
    fn visit(
        &self,
        d: usize,
        mut uv: [f64; 3],
        w: f64,
        bases: &mut Vec<super::Basis>,
        f: &mut impl FnMut([f64; 3], f64, Vec<Shape>),
    ) {
        if d == self.elements.len() {
            f(uv, w, self.patch.tensor(bases));
            return;
        }
        let spans = &self.elements[d];
        if let Some((axis, end)) = self.face
            && axis == d
        {
            let e = &spans[if end { spans.len() - 1 } else { 0 }];
            uv[d] = e.range[usize::from(end)];
            bases.push(e.basis(uv[d]));
            self.visit(d + 1, uv, w, bases, f);
            bases.pop();
            return;
        }
        for e in spans {
            for [a, b] in intervals(self.patch, d, e.range, &uv) {
                for &(x, weight) in &self.rule {
                    uv[d] = a + (b - a) * x;
                    bases.push(e.basis(uv[d]));
                    self.visit(d + 1, uv, w * weight * (b - a), bases, f);
                    bases.pop();
                }
            }
        }
    }
}

pub(super) fn integrate(
    patch: &NurbsPatch,
    order: usize,
    face: Option<(usize, bool)>,
    mut f: impl FnMut([f64; 3], f64, Vec<Shape>),
) {
    let q = Integrator {
        patch,
        elements: patch.axes.iter().map(extraction).collect(),
        rule: gauss_legendre(order),
        face,
    };
    q.visit(0, [0.; 3], 1., &mut vec![], &mut f);
}

pub(super) fn retained(p: &NurbsPatch, uv: &[f64]) -> bool {
    if p.trims.is_empty() {
        return true;
    }
    let mut inside = false;
    for ([x, y], [u, v]) in edges(p) {
        let area = (uv[0] - x) * (v - y) - (uv[1] - y) * (u - x);
        if area.abs() < 1e-14
            && (x.min(u)..=x.max(u)).contains(&uv[0])
            && (y.min(v)..=y.max(v)).contains(&uv[1])
        {
            return true;
        }
        if (x > uv[0]) != (u > uv[0]) && uv[1] < y + (v - y) * (uv[0] - x) / (u - x) {
            inside = !inside;
        }
    }
    inside
}
