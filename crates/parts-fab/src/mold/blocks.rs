use super::*;
use parts_geom::{
    BooleanOp, Contour2D, Profile2D, Vec2, boolean_scene_meshes, cut_pocket, extrude, translate,
};
use serde::Serialize;

#[derive(Clone, Copy, Debug, Serialize)]
pub enum MoldSteel {
    P20,
    H13,
    Al7075T6,
}
#[derive(Clone, Debug)]
pub struct MoldBlockSpec {
    pub part_id: Option<u32>,
    pub pull: Option<Vec3>,
    pub steel: MoldSteel,
    pub margin_mm: f32,
    pub textured: bool,
    pub min_draft_deg: Option<f32>,
    pub cooling_diameter_mm: f32,
    pub conformal: bool,
    pub polymer: MoldPolymer,
    pub voxel_mm: f32,
}
impl Default for MoldBlockSpec {
    fn default() -> Self {
        Self {
            part_id: None,
            pull: None,
            steel: MoldSteel::P20,
            margin_mm: 24.,
            textured: false,
            min_draft_deg: None,
            cooling_diameter_mm: 6.,
            conformal: true,
            polymer: MoldPolymer::ABS,
            voxel_mm: 1.,
        }
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct MoldToolingResult {
    pub parting: PartingLine,
    pub audit: MoldDraftAudit,
    pub core_block: SceneMesh,
    pub cavity_block: SceneMesh,
    pub guide_pins: Vec<Vec3>,
    pub ejector_pins: Vec<Vec3>,
    pub gate: Vec3,
    pub sprue: Vec3,
    pub cooling: CoolingChannelPlan,
    pub fill: MoldFillReport,
}

fn transform(m: &mut SceneMesh, map: impl Fn(Vec3) -> Vec3) {
    m.bounds = Aabb::EMPTY;
    for v in &mut m.vertices {
        let p = map(Vec3::from_array(v.pos));
        m.bounds.include_point(p);
        v.pos = p.to_array();
        v.normal = map(Vec3::from_array(v.normal)).to_array();
    }
    for f in &mut m.faces {
        match &mut f.kind {
            parts_geom::SurfaceKind::Cylinder { axis, .. }
            | parts_geom::SurfaceKind::Torus { axis, .. } => *axis = map(*axis),
            _ => {}
        }
        f.centroid = map(f.centroid);
        f.normal = map(f.normal)
    }
    for e in &mut m.edges {
        e.a = map(Vec3::from_array(e.a)).to_array();
        e.b = map(Vec3::from_array(e.b)).to_array()
    }
    m.parts[0].bounds = m.bounds;
}

pub fn compile_injection_mold(
    scene: &SceneMesh,
    spec: &MoldBlockSpec,
) -> Result<MoldToolingResult, String> {
    let m = component(scene, spec.part_id)?;
    let parting = find_optimal_parting_plane(&m, spec.pull)?;
    let mut audit = audit_moldability(
        &m,
        &parting,
        spec.min_draft_deg
            .unwrap_or(if spec.textured { 3. } else { 1.5 }),
    )?;
    let margin = spec.margin_mm;
    if !margin.is_finite() || margin < 16. || margin < 3. * spec.cooling_diameter_mm {
        return Err("#WALL! insufficient tooling margin".into());
    }
    let frame = Frame::new(parting.pull);
    let mut local = m.clone();
    transform(&mut local, |p| frame.local(p));
    let b = local.bounds;
    let z = parting.offset_mm;
    let center = b.center();
    let (w, h) = (b.size().x + 2. * margin, b.size().y + 2. * margin);
    let mut blank = Profile2D::rect(w, h).translate(center.x, center.y);
    let mut guide_pins = vec![];
    for x in [b.min.x - margin * 0.55, b.max.x + margin * 0.55] {
        for y in [b.min.y - margin * 0.55, b.max.y + margin * 0.55] {
            blank = blank.with_hole(Contour2D::circle(Vec2::new(x, y), 4.));
            guide_pins.push(frame.world(Vec3::new(x, y, z)));
        }
    }
    // Pick an exposed edge at the actual shutoff, with material on both sides.
    let tree = parts_geom::MeshBvh::from_scene(&local);
    let mut gate = None;
    for i in 0..101 {
        let y =
            center.y + ((i + 1) / 2) as f32 * if i % 2 == 0 { 0.009 } else { -0.009 } * b.size().y;
        let from = Vec3::new(b.min.x - 1., y, z);
        if let Some(hit) = tree.ray_cast(from, Vec3::X, 0., f32::INFINITY)
            && [-0.45, 0.45]
                .into_iter()
                .all(|dy| tree.point_inside(hit.point.add(Vec3::new(0.65, dy, -0.45))))
        {
            gate = Some(hit.point);
            break;
        }
    }
    let g = gate.ok_or("#SOLID! no accessible edge gate at shutoff")?;
    let sx = b.min.x - margin * 0.55;
    let sprue = frame.world(Vec3::new(sx, g.y, z));
    // One stepped runner with a 1.2 mm wide rectangular gate in the core.
    let runner = Profile2D::polygon(
        &[
            (sx - 2.6, -2.),
            (g.x - 2., -2.),
            (g.x - 2., -0.6),
            (g.x + 0.65, -0.6),
            (g.x + 0.65, 0.6),
            (g.x - 2., 0.6),
            (g.x - 2., 2.),
            (sx - 2.6, 2.),
        ]
        .map(|(x, y)| Vec2::new(x, g.y + y)),
    );
    let make = |core: bool| -> Result<SceneMesh, String> {
        let (name, base, height) = if core {
            ("core", b.min.z - margin, z - b.min.z + margin)
        } else {
            ("cavity", z, b.max.z - z + margin)
        };
        let mut solid = if core {
            cut_pocket(&extrude(&blank, height, name)?, "runner_gate", &runner, 1.2)?
        } else {
            extrude(
                &blank
                    .clone()
                    .with_hole(Contour2D::circle(Vec2::new(sx, g.y), 1.8)),
                height,
                name,
            )?
        };
        let (material, density) = match spec.steel {
            MoldSteel::P20 => ("P20", 7.85),
            MoldSteel::H13 => ("H13", 7.8),
            MoldSteel::Al7075T6 => ("7075-T6", 2.81),
        };
        solid.material = material.into();
        solid.density_g_cm3 = density;
        let stock = translate(&solid, 0., 0., base).tessellate(0.05);
        let mut result = boolean_scene_meshes(&stock, &local, BooleanOp::Subtract, name)
            .map_err(|e| format!("#SOLID! {name} impression: {e}"))?;
        transform(&mut result, |p| frame.world(p));
        Ok(result)
    };
    let core_block = make(true)?;
    let cavity_block = make(false)?;
    if parting.nonplanar {
        audit
            .diagnostics
            .push("#APPROX! stepped silhouette, inspect planar shutoff and side actions".into())
    }
    let mut ejector_pins = vec![];
    let mut bosses = std::collections::BTreeSet::new();
    for f in &local.faces {
        if f.path.contains("boss")
            && let Some(hit) = tree.ray_cast(
                Vec3::new(f.centroid.x, f.centroid.y, b.min.z - 1.),
                Vec3::Z,
                0.,
                f32::INFINITY,
            )
            && bosses.insert((
                (hit.point.x * 10.).round() as i32,
                (hit.point.y * 10.).round() as i32,
            ))
        {
            ejector_pins.push(frame.world(hit.point))
        }
    }
    if ejector_pins.is_empty() {
        for x in [-0.25, 0., 0.25] {
            for y in [-0.25, 0., 0.25] {
                if let Some(p) = tree.ray_cast(
                    Vec3::new(
                        center.x + x * b.size().x,
                        center.y + y * b.size().y,
                        b.min.z - 1.,
                    ),
                    Vec3::Z,
                    0.,
                    f32::INFINITY,
                ) {
                    ejector_pins.push(frame.world(p.point))
                }
            }
        }
    }
    let gate = frame.world(g);
    let fill = simulate_mold_fill(&m, &[gate], spec.polymer, spec.voxel_mm, parting.pull)?;
    let cooling = cooling::route(
        &m,
        &parting,
        spec.cooling_diameter_mm,
        spec.conformal,
        fill.nominal_wall_mm,
        spec.polymer,
        Some((margin, g.y)),
    )?;
    Ok(MoldToolingResult {
        parting,
        audit,
        core_block,
        cavity_block,
        guide_pins,
        ejector_pins,
        gate,
        sprue,
        cooling,
        fill,
    })
}
