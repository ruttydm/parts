//! Exact geometry benchmarks. Parameter 0 goes counterclockwise from the
//! positive X axis. Parameter 1 runs from the inner to the outer wall.
use super::{Axis, Formulation, IgaProblem, IgaSolution, NurbsPatch};
use std::f64::consts::FRAC_PI_2;

fn ruled(arc: NurbsPatch, outer: Vec<[f64; 3]>) -> NurbsPatch {
    let points = arc
        .points
        .into_iter()
        .zip(outer)
        .flat_map(|(a, b)| [a, b])
        .collect();
    let weights = arc.weights.into_iter().flat_map(|w| [w, w]).collect();
    NurbsPatch::new(vec![arc.axes[0].clone(), Axis::bezier(1)], points, weights)
}
pub fn annular_sector(ri: f64, ro: f64, angle: f64) -> NurbsPatch {
    assert!(ro > ri);
    let arc = NurbsPatch::arc(ri, angle);
    let outer = arc.points.iter().map(|p| p.map(|x| x * ro / ri)).collect();
    ruled(arc, outer)
}
/// Quarter square [0,L]^2 minus one exact circular quadrant. Two insertions
/// leave the arc intact and allow a C0 corner at the far end of the diagonal.
pub fn kirsch_plate(radius: f64, half_width: f64) -> NurbsPatch {
    let l = half_width;
    assert!(l > radius);
    let mut arc = NurbsPatch::arc(radius, FRAC_PI_2);
    arc.insert_knot(0, 0.5);
    arc.insert_knot(0, 0.5);
    ruled(
        arc,
        vec![
            [l, 0., 0.],
            [l, l * 0.5, 0.],
            [l, l, 0.],
            [l * 0.5, l, 0.],
            [0., l, 0.],
        ],
    )
}

fn validate_benchmark(ri: f64, ro: f64, load: f64, n: usize) -> Result<(), String> {
    if n == 0 || ri <= 0. || ro <= ri || !(ro / ri).is_finite() || !load.is_finite() {
        return Err("invalid benchmark geometry, load or refinement".into());
    }
    Ok(())
}

fn refine(p: &mut NurbsPatch, n: usize, ratio: f64) {
    assert!(n > 0);
    for d in 0..2 {
        while p.axes[d].degree < 3 {
            p.elevate_degree(d);
        }
    }
    p.refine(0, n);
    // Geometric spacing in physical radius resolves the steep near-wall gradient.
    for j in 1..n {
        p.insert_knot(
            1,
            (ratio.ln() * j as f64 / n as f64).exp_m1() / (ratio - 1.),
        );
    }
}
fn quadrant(p: NurbsPatch, form: Formulation, young: f64, nu: f64) -> IgaProblem {
    let mut model = IgaProblem::new(p, form, young, nu);
    model.fix_boundary(0, false, 1);
    model.fix_boundary(0, true, 0);
    model
}
/// Uniform far-end traction on x=L. y=L and the circular bore are free.
pub fn kirsch_problem(
    radius: f64,
    half_width: f64,
    tension: f64,
    n: usize,
    young: f64,
    nu: f64,
) -> Result<IgaProblem, String> {
    validate_benchmark(radius, half_width, tension, n)?;
    let mut p = kirsch_plate(radius, half_width);
    refine(&mut p, n, half_width / radius);
    let mut model = quadrant(p, Formulation::PlaneStress, young, nu);
    model.traction(1, true, |_, normal| [tension * normal[0], 0., 0.])?;
    Ok(model)
}
pub fn lame_problem(
    ri: f64,
    ro: f64,
    pressure: f64,
    n: usize,
    young: f64,
    nu: f64,
) -> Result<IgaProblem, String> {
    validate_benchmark(ri, ro, pressure, n)?;
    let mut p = annular_sector(ri, ro, FRAC_PI_2);
    refine(&mut p, n, ro / ri);
    let mut model = quadrant(p, Formulation::PlaneStrain, young, nu);
    model.traction(1, false, |_, normal| normal.map(|v| -pressure * v))?;
    Ok(model)
}
/// Hoop stress on a circle centered at (0,0).
pub fn hoop_stress(s: &super::Stress) -> f64 {
    let [x, y, _] = s.point;
    let a = s.cauchy;
    (y * y * a[0][0] + x * x * a[1][1] - 2. * x * y * a[0][1]) / (x * x + y * y)
}

#[derive(Debug, Clone)]
pub struct Concentration {
    pub kt_factor: f64,
    pub peak_von_mises_mpa: f64,
}
pub(super) fn concentration(
    model: &IgaProblem,
    u: &IgaSolution,
    nominal: f64,
) -> Result<Concentration, String> {
    let mut kt = 0_f64;
    let mut peak = 0_f64;
    for s in model
        .greville_stresses(u)?
        .into_iter()
        .chain(model.gauss_stresses(u)?)
    {
        peak = peak.max(s.von_mises);
        kt = kt.max(hoop_stress(&s).abs() / nominal.abs());
    }
    Ok(Concentration {
        kt_factor: kt,
        peak_von_mises_mpa: peak,
    })
}

/// Constant-section quarter-bend fillet loaded by equilibrated end moments.
/// Nominal stress is the straight-beam outer-fiber bending stress. Pin one
/// end point and suppress the remaining rigid rotation on the same section.
pub(super) fn fillet_problem(
    ri: f64,
    wall: f64,
    nominal: f64,
    n: usize,
    young: f64,
    nu: f64,
) -> Result<IgaProblem, String> {
    validate_benchmark(ri, ri + wall, nominal, n)?;
    let mut p = annular_sector(ri, ri + wall, FRAC_PI_2);
    refine(&mut p, n, (ri + wall) / ri);
    let mut model = IgaProblem::new(p, Formulation::PlaneStress, young, nu);
    let last = model.patch.axes[1].count() - 1;
    model.fixed[0] = [true, true, false];
    model.fixed[last][1] = true;
    for end in [false, true] {
        model.traction(0, end, |[x, y, _], normal| {
            let stress = nominal * (1. - 2. * (x.hypot(y) - ri) / wall);
            normal.map(|v| v * stress)
        })?;
    }
    Ok(model)
}

pub fn evaluate_fillet_kt_iga(
    radius: f64,
    wall: f64,
    nominal_mpa: f64,
    spans: usize,
) -> Result<Concentration, String> {
    if radius <= 0.
        || wall <= 0.
        || spans == 0
        || nominal_mpa == 0.
        || ![radius, wall, nominal_mpa].iter().all(|v| v.is_finite())
    {
        return Err("invalid fillet geometry, load or refinement".into());
    }
    let model = fillet_problem(radius, wall, nominal_mpa, spans, 210_000., 0.3)?;
    concentration(&model, &model.solve()?, nominal_mpa)
}
