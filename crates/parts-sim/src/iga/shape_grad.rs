//! Analytical compliance derivatives for fixed control forces and supports.
use super::{IgaProblem, IgaSolution, Vector, solver::dot};

/// Return dc/dP for every Cartesian control point. Geometry changes keep
/// weights, knots and parameter-space trim loops fixed. Pressure or other
/// geometry-dependent loads require a separate 2 u^T df contribution.
pub fn compute_iga_shape_gradients(
    problem: &IgaProblem,
    u: &IgaSolution,
) -> Result<Vec<Vector>, String> {
    let mut dc = vec![[0.; 3]; problem.patch.points.len()];
    if u.displacement.len() != dc.len() {
        return Err("solution and patch have different control counts".into());
    }
    let d = problem.patch.axes.len();
    problem.samples(|_, dv, q| {
        let h = q.displacement_gradient(u);
        let sigma = problem.stress_tensor(h);
        let energy: f64 = h.iter().zip(sigma).map(|(&a, b)| dot(a, b)).sum();
        // dJ = e_k (dR/dxi)^T, d(det J)/det J = grad(R)_k,
        // dH = -H e_k grad(R)^T, where H = grad(u).
        for &(i, g) in &q.gradients {
            let force = sigma.map(|s| dot(s, g));
            for (k, &gk) in g[..d].iter().enumerate() {
                let work: f64 = (0..d).map(|j| force[j] * h[j][k]).sum();
                dc[i][k] += dv * (2. * work - energy * gk);
            }
        }
    })?;
    Ok(dc)
}
