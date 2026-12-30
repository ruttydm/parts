//! Single-depth product nest plus optional independent accessory pocket.
//! Route POCKET layers from the top, then cut the stock perimeter. For
//! waterjet use separate through-cut layers laminated onto a solid base.
#![forbid(unsafe_code)]
use super::{
    FoamMaterial,
    drawing::{self, Point, edges},
    silhouette::Projection,
};
use parts_geom::{BRepAssembly, BRepSolid, Contour2D, Profile2D, SceneMesh, box_solid, cut_pocket};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FoamCradle {
    pub mesh: SceneMesh,
    pub solid: BRepSolid,
    pub stock_mm: [f64; 3],
    pub cushion_mm: f64,
    pub product_mm: [f64; 3],
    /// Subtract this point in model coordinates, then permute by axes
    /// and project XY onto (u, perpendicular to u). Add pocket_center_mm.
    pub model_center_mm: [f64; 3],
    pub axes: [usize; 3],
    pub u: [f64; 2],
    pub pocket_center_mm: [f64; 3],
    pub pocket: Vec<Point>,
    pub pocket_depth_mm: f64,
    pub scoop_radius_mm: f64,
    pub accessory: Option<Vec<Point>>,
    pub accessory_depth_mm: Option<f64>,
}

fn points(c: &Contour2D) -> Vec<Point> {
    c.points.iter().map(|p| [p.x as f64, p.y as f64]).collect()
}

pub fn export_foam_dxf(foam: &FoamCradle) -> String {
    let [l, w, _] = foam.stock_mm;
    let (a, b) = (l * 0.5, w * 0.5);
    let path = [[-a, -b], [a, -b], [a, b], [-a, b]];
    let mut layers = vec![
        ("CUT", edges(&path).collect()),
        ("POCKET", edges(&foam.pocket).collect()),
    ];
    if let Some(p) = &foam.accessory {
        layers.push(("ACCESSORY", edges(p).collect()));
    }
    drawing::dxf(&layers)
}

pub(super) fn build(
    proj: &Projection,
    cushion: f64,
    foam: FoamMaterial,
    accessory: Option<[f64; 3]>,
) -> Result<FoamCradle, String> {
    let [l, w, h] = proj.size;
    let radius = 12_f64.min(l * 0.22).min(w * 0.4);
    let mut cavity = Profile2D::polygon(&super::silhouette::clearance(&proj.outline)?.points);
    if !drawing::simple(&points(&cavity.outer)) {
        return Err("#SOLID! 1 mm clearance intersects a narrow silhouette feature".into());
    }
    // Intersect the actual opposed walls with the pocket centreline. A
    // circle centred on a straight wall leaves a semicircular finger recess.
    let mut ys = Vec::new();
    for [[x, y], [a, b]] in edges(&points(&cavity.outer)) {
        if (x > 0.) != (a > 0.) {
            ys.push(y - x * (b - y) / (a - x));
        }
    }
    ys.sort_by(f64::total_cmp);
    if ys.len() < 2 {
        return Err("#SOLID! missing walls for lift scoops".into());
    }
    for y in [ys[0], ys[ys.len() - 1]] {
        let scoop = Profile2D::circle(2. * radius as f32).translate(0., y as f32);
        let union = cavity.union_2d(&scoop);
        if union.area() <= cavity.area()
            || !union.holes.is_empty()
            || !drawing::simple(&points(&union.outer))
        {
            return Err("#SOLID! invalid finger scoop union".into());
        }
        cavity = union;
    }
    let (lo, hi) = cavity.outer.bounds();
    let nest_l = 2. * (hi.x.max(-lo.x) as f64).max(l * 0.5 + 1.);
    let nest_w = 2. * (hi.y.max(-lo.y) as f64).max(w * 0.5 + 1.);
    let [al, aw, ah] = accessory
        .map(|[x, y, z]| [x + 2., y + 2., z + 1.])
        .unwrap_or_default();
    let extra = if accessory.is_some() {
        al + cushion
    } else {
        0.
    };
    let depth = h + 1.;
    let stock_mm = [
        nest_l + extra + 2. * cushion,
        nest_w.max(aw) + 2. * cushion,
        depth.max(ah) + cushion,
    ]
    .map(|s| s as f32 as f64);
    let [sx, sy, sz] = stock_mm;
    let shift = -extra * 0.5;
    cavity = cavity.translate(shift as f32, 0.);
    let stock = box_solid(sx as f32, sy as f32, sz as f32, "cradle")?;
    let mut solid = cut_pocket(&stock, "product", &cavity, depth as f32)?;
    let accessory_path = if accessory.is_some() {
        let bag =
            Profile2D::rect(al as f32, aw as f32).translate(((nest_l + cushion) * 0.5) as f32, 0.);
        solid = cut_pocket(&solid, "accessory", &bag, ah as f32)?;
        Some(points(&bag.outer))
    } else {
        None
    };
    solid.density_g_cm3 = (foam.curve().density_kg_m3 / 1000.) as f32;
    solid.material = format!("{foam:?}");
    let topo = solid.validate_topology();
    if !topo.valid || !topo.watertight || topo.volume_mm3 <= 0. {
        return Err(format!("#SOLID! invalid cradle topology {:?}", topo.errors));
    }
    let mesh = BRepAssembly::to_scene_mesh("CNC foam cradle", std::slice::from_ref(&solid), 0.05);
    if !mesh.watertight || mesh.parts[0].volume_mm3 <= 0. {
        return Err("#SOLID! cradle tessellation is open or inverted".into());
    }
    Ok(FoamCradle {
        mesh,
        solid,
        stock_mm,
        cushion_mm: cushion,
        product_mm: proj.size,
        model_center_mm: proj.center,
        axes: proj.axes,
        u: proj.u,
        pocket_center_mm: [shift, 0., sz - depth + h * 0.5],
        pocket: points(&cavity.outer),
        pocket_depth_mm: depth,
        scoop_radius_mm: radius,
        accessory: accessory_path,
        accessory_depth_mm: accessory.map(|_| ah),
    })
}
