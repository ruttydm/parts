//! Resolve product occurrences, representation links and world transforms.

use super::lexer::{StepEntity, StepVal};
use super::units::UnitScales;
use crate::nurbs::{Vec3d, ortho_basis_d};
use std::collections::{HashMap, HashSet, VecDeque};

#[derive(Debug, Clone, Copy)]
pub(super) struct Transform3d {
    /// 3x3 matrix rows `[row0, row1, row2]`.
    m: [[f64; 3]; 3],
    /// Translation vector in mm.
    t: [f64; 3],
}

impl Transform3d {
    pub(super) const IDENTITY: Self = Self {
        m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0, 0.0, 0.0],
    };

    fn from_axis2(origin: Vec3d, z_axis: Vec3d, x_axis: Vec3d) -> Self {
        let z = z_axis.normalize();
        let mut y = z.cross(x_axis);
        if y.len_sq() < 1e-12 {
            let (ox, oy) = ortho_basis_d(z);
            return Self {
                m: [[ox.x, oy.x, z.x], [ox.y, oy.y, z.y], [ox.z, oy.z, z.z]],
                t: origin.to_array(),
            };
        }
        y = y.normalize();
        let x = y.cross(z).normalize();
        Self {
            m: [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]],
            t: origin.to_array(),
        }
    }

    /// Exact rigid inverse (`R^T`, `-R^T * t`).
    fn inverse_rigid(&self) -> Self {
        let rt = [
            [self.m[0][0], self.m[1][0], self.m[2][0]],
            [self.m[0][1], self.m[1][1], self.m[2][1]],
            [self.m[0][2], self.m[1][2], self.m[2][2]],
        ];
        let mut inv_t = [0.0f64; 3];
        for r in 0..3 {
            inv_t[r] = -(rt[r][0] * self.t[0] + rt[r][1] * self.t[1] + rt[r][2] * self.t[2]);
        }
        Self { m: rt, t: inv_t }
    }

    /// Compose `self * rhs` (apply `rhs`, then `self`).
    fn mul(&self, rhs: &Self) -> Self {
        let mut m = [[0.0f64; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                m[r][c] = self.m[r][0] * rhs.m[0][c]
                    + self.m[r][1] * rhs.m[1][c]
                    + self.m[r][2] * rhs.m[2][c];
            }
        }
        let mut t = [0.0f64; 3];
        for r in 0..3 {
            t[r] = self.m[r][0] * rhs.t[0]
                + self.m[r][1] * rhs.t[1]
                + self.m[r][2] * rhs.t[2]
                + self.t[r];
        }
        Self { m, t }
    }

    #[inline]
    pub(super) fn transform_point(&self, p: Vec3d) -> Vec3d {
        Vec3d::new(
            self.m[0][0] * p.x + self.m[0][1] * p.y + self.m[0][2] * p.z + self.t[0],
            self.m[1][0] * p.x + self.m[1][1] * p.y + self.m[1][2] * p.z + self.t[1],
            self.m[2][0] * p.x + self.m[2][1] * p.y + self.m[2][2] * p.z + self.t[2],
        )
    }

    #[inline]
    pub(super) fn transform_dir(&self, d: Vec3d) -> Vec3d {
        Vec3d::new(
            self.m[0][0] * d.x + self.m[0][1] * d.y + self.m[0][2] * d.z,
            self.m[1][0] * d.x + self.m[1][1] * d.y + self.m[1][2] * d.z,
            self.m[2][0] * d.x + self.m[2][1] * d.y + self.m[2][2] * d.z,
        )
        .normalize()
    }

    pub(super) fn determinant(&self) -> f64 {
        let a = self.m;
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    }
}

#[derive(Debug, Clone)]
struct ShapeRepInfo {
    name: String,
    items: Vec<usize>,
    ctx_id: Option<usize>,
}

#[derive(Debug, Clone)]
struct AssemblyEdge {
    child_rep: usize,
    transform: Transform3d,
    occ_name: String,
    child_pd: Option<usize>,
    mapped_item_id: Option<usize>,
}

#[derive(Debug, Clone)]
pub(super) struct ResolvedSolidInstance {
    pub(super) part_name: String,
    pub(super) solid_id: usize,
    pub(super) rep_id: Option<usize>,
    pub(super) mapped_item_id: Option<usize>,
    pub(super) world_xform: Transform3d,
    pub(super) units: UnitScales,
}

fn is_generic_solid_name(s: &str) -> bool {
    let t = s.trim();
    if t.is_empty() {
        return true;
    }
    let up = t.to_ascii_uppercase();
    if matches!(
        up.as_str(),
        "NONE"
            | "SOLID"
            | "BODY"
            | "BREP"
            | "MANIFOLD_SOLID_BREP"
            | "FACETED_BREP"
            | "SHAPE"
            | "PART"
            | "SHELL"
            | "DEFAULT"
    ) {
        return true;
    }
    up.starts_with("OPEN CASCADE")
        || up.starts_with("BOSS-EXTRUDE")
        || up.starts_with("CUT-EXTRUDE")
        || up.starts_with("EXTRUDE")
        || up.starts_with("REVOLVE")
        || up.starts_with("FILLET")
        || up.starts_with("CHAMFER")
        || (up.starts_with("BODY") && up[4..].chars().all(|c| c.is_ascii_digit()))
        || (up.starts_with("SOLID") && up[5..].chars().all(|c| c.is_ascii_digit()))
}

fn is_solid_container(ent: &StepEntity) -> bool {
    matches!(
        ent.kind(),
        Some(
            "MANIFOLD_SOLID_BREP"
                | "BREP_WITH_VOIDS"
                | "FACETED_BREP"
                | "SHELL_BASED_SURFACE_MODEL"
        )
    )
}

fn is_shape_rep_kind(kind: &str) -> bool {
    matches!(
        kind,
        "SHAPE_REPRESENTATION"
            | "ADVANCED_BREP_SHAPE_REPRESENTATION"
            | "FACETED_BREP_SHAPE_REPRESENTATION"
            | "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
            | "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION"
            | "NON_MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
    )
}

pub(super) fn parse_raw_point_vec3d(ent: &StepEntity) -> Option<Vec3d> {
    let args = ent.simple_args()?;
    // CARTESIAN_POINT('name', (x, y, z)) or DIRECTION('name', (dx, dy, dz))
    let list = args.get(1)?.as_list()?;
    let x = list.first()?.as_f64()?;
    let y = list.get(1)?.as_f64()?;
    let z = list.get(2).and_then(StepVal::as_f64).unwrap_or(0.0);
    Some(Vec3d::new(x, y, z))
}

pub(super) fn eval_axis2_placement(
    ax_id: usize,
    entities: &HashMap<usize, StepEntity>,
    raw_points: &HashMap<usize, Vec3d>,
    raw_dirs: &HashMap<usize, Vec3d>,
    length_scale: f64,
) -> Option<(Vec3d, Vec3d, Vec3d)> {
    let ent = entities.get(&ax_id)?;
    let args = ent
        .sub_args("AXIS2_PLACEMENT_3D")
        .or_else(|| ent.sub_args("AXIS1_PLACEMENT"))?;
    let loc_id = args.get(1)?.as_ref()?;
    let origin = raw_points.get(&loc_id)?.scale(length_scale);
    let z = args
        .get(2)
        .and_then(StepVal::as_ref)
        .and_then(|id| raw_dirs.get(&id).copied())
        .map(Vec3d::normalize)
        .unwrap_or(Vec3d::Z);
    let ref_x = args
        .get(3)
        .and_then(StepVal::as_ref)
        .and_then(|id| raw_dirs.get(&id).copied())
        .map(Vec3d::normalize)
        .unwrap_or_else(|| ortho_basis_d(z).0);
    let y_raw = z.cross(ref_x);
    let (x, _y) = if y_raw.len_sq() > 1e-12 {
        let y = y_raw.normalize();
        (y.cross(z).normalize(), y)
    } else {
        ortho_basis_d(z)
    };
    Some((origin, z, x))
}

pub(super) fn resolve_assembly_instances(
    entities: &HashMap<usize, StepEntity>,
    ordered_ids: &[usize],
    raw_points: &HashMap<usize, Vec3d>,
    raw_dirs: &HashMap<usize, Vec3d>,
    ctx_scales: &HashMap<usize, UnitScales>,
    default_units: UnitScales,
    fallback_name: &str,
) -> Vec<ResolvedSolidInstance> {
    // 1. PRODUCT -> PDF -> PD -> name
    let mut product_name: HashMap<usize, String> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent.sub_args("PRODUCT")
        {
            let pid = args.first().and_then(StepVal::as_str).unwrap_or("").trim();
            let pname = args.get(1).and_then(StepVal::as_str).unwrap_or("").trim();
            let chosen = if !pname.is_empty() { pname } else { pid };
            if !chosen.is_empty() {
                product_name.insert(id, chosen.to_string());
            }
        }
    }

    let mut pdf_to_prod: HashMap<usize, usize> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent
                .sub_args("PRODUCT_DEFINITION_FORMATION")
                .or_else(|| ent.sub_args("PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE"))
            && let Some(prod_id) = args.get(2).and_then(StepVal::as_ref)
        {
            pdf_to_prod.insert(id, prod_id);
        }
    }

    let mut pd_name: HashMap<usize, String> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent.sub_args("PRODUCT_DEFINITION")
            && let Some(pdf_id) = args.get(2).and_then(StepVal::as_ref)
            && let Some(&prod_id) = pdf_to_prod.get(&pdf_id)
            && let Some(nm) = product_name.get(&prod_id)
        {
            pd_name.insert(id, nm.clone());
        }
    }

    // 2. PRODUCT_DEFINITION_SHAPE -> definition ref (either PD or NAUO)
    let mut pds_to_def: HashMap<usize, usize> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent.sub_args("PRODUCT_DEFINITION_SHAPE")
            && let Some(def_id) = args.get(2).and_then(StepVal::as_ref)
        {
            pds_to_def.insert(id, def_id);
        }
    }

    // 3. SHAPE_REPRESENTATIONs (all subtypes)
    let mut reps: HashMap<usize, ShapeRepInfo> = HashMap::new();
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let Some(kind) = ent.kind() else {
            continue;
        };
        if !is_shape_rep_kind(kind) {
            continue;
        }
        let Some(args) = ent.simple_args() else {
            continue;
        };
        let rname = args
            .first()
            .and_then(StepVal::as_str)
            .unwrap_or("")
            .trim()
            .to_string();
        let mut items = Vec::new();
        if let Some(item_val) = args.get(1) {
            item_val.collect_refs(&mut items);
        }
        let ctx_id = args.get(2).and_then(StepVal::as_ref);
        reps.insert(
            id,
            ShapeRepInfo {
                name: rname,
                items,
                ctx_id,
            },
        );
    }

    let rep_units = |rep_id: usize| -> UnitScales {
        reps.get(&rep_id)
            .and_then(|r| r.ctx_id)
            .and_then(|cid| ctx_scales.get(&cid).copied())
            .unwrap_or(default_units)
    };

    // 4. SHAPE_DEFINITION_REPRESENTATION(#pds, #rep) -> map PD <-> rep
    let mut pd_to_reps: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut rep_to_pd: HashMap<usize, usize> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent.sub_args("SHAPE_DEFINITION_REPRESENTATION")
            && let (Some(pds_id), Some(rep_id)) = (
                args.first().and_then(StepVal::as_ref),
                args.get(1).and_then(StepVal::as_ref),
            )
            && let Some(&pd_id) = pds_to_def.get(&pds_id)
        {
            pd_to_reps.entry(pd_id).or_default().push(rep_id);
            rep_to_pd.entry(rep_id).or_insert(pd_id);
        }
    }

    // 5. Non-transformed SHAPE_REPRESENTATION_RELATIONSHIP links (e.g. SHAPE_REP -> ADVANCED_BREP_SHAPE_REP)
    let mut plain_rep_links: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut linked_child_reps: HashSet<usize> = HashSet::new();
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        if ent.has_sub("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION") {
            continue;
        }
        if let Some(args) = ent.sub_args("SHAPE_REPRESENTATION_RELATIONSHIP")
            && args.len() >= 4
            && let (Some(r1), Some(r2)) = (args[2].as_ref(), args[3].as_ref())
            && reps.contains_key(&r1)
            && reps.contains_key(&r2)
        {
            plain_rep_links.entry(r1).or_default().push(r2);
            plain_rep_links.entry(r2).or_default().push(r1);
            // If r2 is an ADVANCED_BREP/MANIFOLD_SURFACE rep linked from a base SHAPE_REPRESENTATION r1,
            // mark r2 as attached so it isn't emitted twice as an independent root.
            let r1_has_pd = rep_to_pd.contains_key(&r1);
            let r2_has_pd = rep_to_pd.contains_key(&r2);
            if r1_has_pd && !r2_has_pd {
                linked_child_reps.insert(r2);
            } else if r2_has_pd && !r1_has_pd {
                linked_child_reps.insert(r1);
            } else if reps.get(&r1).is_some_and(|ri| {
                !ri.items
                    .iter()
                    .any(|it| entities.get(it).is_some_and(is_solid_container))
            }) {
                linked_child_reps.insert(r2);
            }
        }
    }

    // Helper: parse ITEM_DEFINED_TRANSFORMATION(#ax_from, #ax_to) -> T_to * T_from^{-1}
    let compute_idt =
        |idt_id: usize, from_scale: f64, to_scale: f64, swap_order: bool| -> Option<Transform3d> {
            let ent = entities.get(&idt_id)?;
            let args = ent.sub_args("ITEM_DEFINED_TRANSFORMATION")?;
            let ax1_id = args.get(2)?.as_ref()?;
            let ax2_id = args.get(3)?.as_ref()?;
            let (from_id, to_id) = if swap_order {
                (ax2_id, ax1_id)
            } else {
                (ax1_id, ax2_id)
            };
            let (o1, z1, x1) =
                eval_axis2_placement(from_id, entities, raw_points, raw_dirs, from_scale)?;
            let (o2, z2, x2) =
                eval_axis2_placement(to_id, entities, raw_points, raw_dirs, to_scale)?;
            let t_from = Transform3d::from_axis2(o1, z1, x1);
            let t_to = Transform3d::from_axis2(o2, z2, x2);
            Some(t_to.mul(&t_from.inverse_rigid()))
        };

    // 6. Assembly edges from CONTEXT_DEPENDENT_SHAPE_REPRESENTATION + NAUO + RRWT
    let mut assembly_edges: HashMap<usize, Vec<AssemblyEdge>> = HashMap::new();
    let mut child_reps_in_asm: HashSet<usize> = HashSet::new();
    let mut parent_reps_in_asm: HashSet<usize> = HashSet::new();
    let mut consumed_rrwt: HashSet<usize> = HashSet::new();

    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let Some(cdsr_args) = ent.sub_args("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") else {
            continue;
        };
        let Some(rr_id) = cdsr_args.first().and_then(StepVal::as_ref) else {
            continue;
        };
        let Some(pds_id) = cdsr_args.get(1).and_then(StepVal::as_ref) else {
            continue;
        };
        let Some(rr_ent) = entities.get(&rr_id) else {
            continue;
        };
        let Some((rep_1, rep_2, idt_id)) = extract_rrwt(rr_ent) else {
            continue;
        };
        consumed_rrwt.insert(rr_id);

        // Resolve NAUO (relating = parent_pd, related = child_pd)
        let mut parent_pd = None;
        let mut child_pd = None;
        let mut occ_name = String::new();
        if let Some(&nauo_id) = pds_to_def.get(&pds_id)
            && let Some(nauo_ent) = entities.get(&nauo_id)
            && let Some(nargs) = nauo_ent.sub_args("NEXT_ASSEMBLY_USAGE_OCCURRENCE")
        {
            let nid = nargs.first().and_then(StepVal::as_str).unwrap_or("").trim();
            let nname = nargs.get(1).and_then(StepVal::as_str).unwrap_or("").trim();
            let rdes = nargs.get(5).and_then(StepVal::as_str).unwrap_or("").trim();
            occ_name = if !nname.is_empty() {
                nname.to_string()
            } else if !rdes.is_empty() {
                rdes.to_string()
            } else {
                nid.to_string()
            };
            parent_pd = nargs.get(3).and_then(StepVal::as_ref);
            child_pd = nargs.get(4).and_then(StepVal::as_ref);
        }

        // Determine (parent_rep, child_rep) cleanly:
        // Standard ISO-10303-214/OCCT/Fusion/SolidWorks puts rep_1 = child, rep_2 = parent.
        let (parent_rep, child_rep, swap_axes) = if let (Some(ppd), Some(cpd)) =
            (parent_pd, child_pd)
        {
            let r1_is_parent = pd_to_reps.get(&ppd).is_some_and(|v| v.contains(&rep_1));
            let r2_is_child = pd_to_reps.get(&cpd).is_some_and(|v| v.contains(&rep_2));
            let r1_is_child = pd_to_reps.get(&cpd).is_some_and(|v| v.contains(&rep_1));
            let r2_is_parent = pd_to_reps.get(&ppd).is_some_and(|v| v.contains(&rep_2));
            if r1_is_parent && r2_is_child && !(r1_is_child && r2_is_parent) {
                // Reversed rep order: check whether ITEM_DEFINED_TRANSFORMATION axes were also reversed.
                let mut swap = false;
                if let Some(idt_ent) = entities.get(&idt_id)
                    && let Some(iargs) = idt_ent.sub_args("ITEM_DEFINED_TRANSFORMATION")
                    && let (Some(ax1), Some(ax2)) = (
                        iargs.get(2).and_then(StepVal::as_ref),
                        iargs.get(3).and_then(StepVal::as_ref),
                    )
                {
                    let ax1_in_parent = reps.get(&rep_1).is_some_and(|r| r.items.contains(&ax1));
                    let ax1_in_child = reps.get(&rep_2).is_some_and(|r| r.items.contains(&ax1));
                    let ax2_in_child = reps.get(&rep_2).is_some_and(|r| r.items.contains(&ax2));
                    if ax1 != ax2 && ax1_in_parent && !ax1_in_child && ax2_in_child {
                        swap = true;
                    }
                }
                (rep_1, rep_2, swap)
            } else {
                (rep_2, rep_1, false)
            }
        } else {
            (rep_2, rep_1, false)
        };

        let c_scale = rep_units(child_rep).length_to_mm;
        let p_scale = rep_units(parent_rep).length_to_mm;
        let xform =
            compute_idt(idt_id, c_scale, p_scale, swap_axes).unwrap_or(Transform3d::IDENTITY);

        assembly_edges
            .entry(parent_rep)
            .or_default()
            .push(AssemblyEdge {
                child_rep,
                transform: xform,
                occ_name,
                child_pd,
                mapped_item_id: None,
            });
        parent_reps_in_asm.insert(parent_rep);
        child_reps_in_asm.insert(child_rep);
    }

    // 7. Standalone RRWT without CDSR (some lightweight STEP exporters)
    for &id in ordered_ids {
        if consumed_rrwt.contains(&id) {
            continue;
        }
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let Some((rep_1, rep_2, idt_id)) = extract_rrwt(ent) else {
            continue;
        };
        let c_scale = rep_units(rep_1).length_to_mm;
        let p_scale = rep_units(rep_2).length_to_mm;
        let xform = compute_idt(idt_id, c_scale, p_scale, false).unwrap_or(Transform3d::IDENTITY);
        assembly_edges.entry(rep_2).or_default().push(AssemblyEdge {
            child_rep: rep_1,
            transform: xform,
            occ_name: String::new(),
            child_pd: rep_to_pd.get(&rep_1).copied(),
            mapped_item_id: None,
        });
        parent_reps_in_asm.insert(rep_2);
        child_reps_in_asm.insert(rep_1);
    }

    // 8. MAPPED_ITEM / REPRESENTATION_MAP edges inside SHAPE_REPRESENTATIONs
    for (&rep_id, rinfo) in &reps {
        let p_scale = rep_units(rep_id).length_to_mm;
        for &item_id in &rinfo.items {
            let Some(item_ent) = entities.get(&item_id) else {
                continue;
            };
            let Some(mi_args) = item_ent.sub_args("MAPPED_ITEM") else {
                continue;
            };
            let mi_name = mi_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .trim()
                .to_string();
            let Some(rmap_id) = mi_args.get(1).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(target_ax_id) = mi_args.get(2).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(rmap_ent) = entities.get(&rmap_id) else {
                continue;
            };
            let Some(rm_args) = rmap_ent.sub_args("REPRESENTATION_MAP") else {
                continue;
            };
            let Some(origin_ax_id) = rm_args.first().and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(mapped_rep_id) = rm_args.get(1).and_then(StepVal::as_ref) else {
                continue;
            };
            let c_scale = rep_units(mapped_rep_id).length_to_mm;
            let xform = if let (Some((o1, z1, x1)), Some((o2, z2, x2))) = (
                eval_axis2_placement(origin_ax_id, entities, raw_points, raw_dirs, c_scale),
                eval_axis2_placement(target_ax_id, entities, raw_points, raw_dirs, p_scale),
            ) {
                Transform3d::from_axis2(o2, z2, x2)
                    .mul(&Transform3d::from_axis2(o1, z1, x1).inverse_rigid())
            } else {
                Transform3d::IDENTITY
            };

            assembly_edges
                .entry(rep_id)
                .or_default()
                .push(AssemblyEdge {
                    child_rep: mapped_rep_id,
                    transform: xform,
                    occ_name: mi_name,
                    child_pd: rep_to_pd.get(&mapped_rep_id).copied(),
                    mapped_item_id: Some(item_id),
                });
            parent_reps_in_asm.insert(rep_id);
            child_reps_in_asm.insert(mapped_rep_id);
        }
    }

    // Also mark plain-linked reps of any child_rep as part of the assembly so they don't spawn as extra roots
    let mut child_or_linked = child_reps_in_asm.clone();
    {
        let mut q: VecDeque<usize> = child_reps_in_asm.iter().copied().collect();
        while let Some(r) = q.pop_front() {
            if let Some(nbrs) = plain_rep_links.get(&r) {
                for &nb in nbrs {
                    if child_or_linked.insert(nb) {
                        q.push_back(nb);
                    }
                }
            }
        }
    }

    // 9. Determine root representations
    let mut root_reps: Vec<usize> = Vec::new();
    for &rep_id in ordered_ids {
        if !reps.contains_key(&rep_id) {
            continue;
        }
        if child_or_linked.contains(&rep_id) {
            continue;
        }
        if parent_reps_in_asm.contains(&rep_id) {
            root_reps.push(rep_id);
            continue;
        }
        if linked_child_reps.contains(&rep_id) {
            continue;
        }
        // Check if rep (or plain-linked rep) directly holds solids
        let rinfo = &reps[&rep_id];
        let has_solids = rinfo
            .items
            .iter()
            .any(|it| entities.get(it).is_some_and(is_solid_container));
        let linked_has_solids = plain_rep_links.get(&rep_id).is_some_and(|links| {
            links.iter().any(|l| {
                reps.get(l).is_some_and(|ri| {
                    ri.items
                        .iter()
                        .any(|it| entities.get(it).is_some_and(is_solid_container))
                })
            })
        });
        if has_solids || linked_has_solids {
            root_reps.push(rep_id);
        }
    }

    // 10. Traverse assembly DAG from every root collecting world-transformed solid instances
    let mut instances: Vec<ResolvedSolidInstance> = Vec::new();

    #[allow(clippy::too_many_arguments)]
    fn walk_rep(
        rep_id: usize,
        world_xform: Transform3d,
        occ_hint: Option<&str>,
        pd_hint: Option<usize>,
        mapped_item_id: Option<usize>,
        path_visited: &mut HashSet<usize>,
        entities: &HashMap<usize, StepEntity>,
        reps: &HashMap<usize, ShapeRepInfo>,
        plain_rep_links: &HashMap<usize, Vec<usize>>,
        assembly_edges: &HashMap<usize, Vec<AssemblyEdge>>,
        rep_to_pd: &HashMap<usize, usize>,
        pd_name: &HashMap<usize, String>,
        ctx_scales: &HashMap<usize, UnitScales>,
        default_units: UnitScales,
        fallback_name: &str,
        out: &mut Vec<ResolvedSolidInstance>,
    ) {
        if !path_visited.insert(rep_id) {
            return;
        }
        let Some(rinfo) = reps.get(&rep_id) else {
            path_visited.remove(&rep_id);
            return;
        };

        let units = rinfo
            .ctx_id
            .and_then(|cid| ctx_scales.get(&cid).copied())
            .unwrap_or(default_units);
        let cur_pd = rep_to_pd.get(&rep_id).copied().or(pd_hint);
        let cur_prod_name = cur_pd.and_then(|pid| pd_name.get(&pid).map(String::as_str));

        // Direct solids inside this representation
        let direct_solids: Vec<usize> = rinfo
            .items
            .iter()
            .copied()
            .filter(|it| entities.get(it).is_some_and(is_solid_container))
            .collect();

        let multi_solid = direct_solids.len() > 1;
        for (sidx, solid_id) in direct_solids.into_iter().enumerate() {
            let solid_raw_name = entities
                .get(&solid_id)
                .and_then(StepEntity::first_string)
                .unwrap_or("")
                .trim();

            let chosen_name = choose_part_name(
                solid_raw_name,
                occ_hint,
                cur_prod_name,
                &rinfo.name,
                fallback_name,
                multi_solid,
                sidx,
            );

            out.push(ResolvedSolidInstance {
                part_name: chosen_name,
                solid_id,
                rep_id: Some(rep_id),
                mapped_item_id,
                world_xform,
                units,
            });
        }

        // Follow plain SHAPE_REPRESENTATION_RELATIONSHIP links (same world transform)
        if let Some(links) = plain_rep_links.get(&rep_id) {
            for &linked_id in links {
                walk_rep(
                    linked_id,
                    world_xform,
                    occ_hint,
                    cur_pd,
                    mapped_item_id,
                    path_visited,
                    entities,
                    reps,
                    plain_rep_links,
                    assembly_edges,
                    rep_to_pd,
                    pd_name,
                    ctx_scales,
                    default_units,
                    fallback_name,
                    out,
                );
            }
        }

        // Follow outgoing assembly / MAPPED_ITEM transforms
        if let Some(edges) = assembly_edges.get(&rep_id) {
            for edge in edges {
                let child_xform = world_xform.mul(&edge.transform);
                let next_occ = if !edge.occ_name.is_empty() {
                    Some(edge.occ_name.as_str())
                } else {
                    None
                };
                walk_rep(
                    edge.child_rep,
                    child_xform,
                    next_occ,
                    edge.child_pd,
                    edge.mapped_item_id.or(mapped_item_id),
                    path_visited,
                    entities,
                    reps,
                    plain_rep_links,
                    assembly_edges,
                    rep_to_pd,
                    pd_name,
                    ctx_scales,
                    default_units,
                    fallback_name,
                    out,
                );
            }
        }

        path_visited.remove(&rep_id);
    }

    let mut path_visited = HashSet::new();
    for root_id in root_reps {
        walk_rep(
            root_id,
            Transform3d::IDENTITY,
            None,
            None,
            None,
            &mut path_visited,
            entities,
            &reps,
            &plain_rep_links,
            &assembly_edges,
            &rep_to_pd,
            &pd_name,
            ctx_scales,
            default_units,
            fallback_name,
            &mut instances,
        );
    }

    // Fallback: STEP files with no SHAPE_REPRESENTATION (e.g. minimal standalone MANIFOLD_SOLID_BREP)
    if instances.is_empty() {
        let single_prod = if pd_name.len() == 1 {
            pd_name.values().next().map(String::as_str)
        } else {
            None
        };
        let direct: Vec<usize> = ordered_ids
            .iter()
            .copied()
            .filter(|id| entities.get(id).is_some_and(is_solid_container))
            .collect();
        let multi = direct.len() > 1;
        for (sidx, solid_id) in direct.into_iter().enumerate() {
            let sname = entities
                .get(&solid_id)
                .and_then(StepEntity::first_string)
                .unwrap_or("")
                .trim();
            let chosen = choose_part_name(sname, None, single_prod, "", fallback_name, multi, sidx);
            instances.push(ResolvedSolidInstance {
                part_name: chosen,
                solid_id,
                rep_id: None,
                mapped_item_id: None,
                world_xform: Transform3d::IDENTITY,
                units: default_units,
            });
        }
    }

    // Deduplicate identical (solid_id, quantized_transform) instances (e.g. KiCad/OCCT files where a solid
    // is listed in both an ADVANCED_BREP_SHAPE_REPRESENTATION and a parent SHAPE_REPRESENTATION at identity).
    let mut seen_placed: HashSet<(usize, [i64; 12])> = HashSet::new();
    instances.retain(|inst| {
        let q = |v: f64| -> i64 { (v * 10_000.0).round() as i64 };
        let m = inst.world_xform.m;
        let t = inst.world_xform.t;
        let key = [
            q(m[0][0]),
            q(m[0][1]),
            q(m[0][2]),
            q(m[1][0]),
            q(m[1][1]),
            q(m[1][2]),
            q(m[2][0]),
            q(m[2][1]),
            q(m[2][2]),
            q(t[0]),
            q(t[1]),
            q(t[2]),
        ];
        seen_placed.insert((inst.solid_id, key))
    });

    // Disambiguate duplicate part names cleanly (e.g. multiple instances of the same bolt/pin)
    let mut name_totals: HashMap<String, usize> = HashMap::new();
    for inst in &instances {
        *name_totals.entry(inst.part_name.clone()).or_insert(0) += 1;
    }
    let mut name_seen: HashMap<String, usize> = HashMap::new();
    for inst in &mut instances {
        if name_totals.get(&inst.part_name).copied().unwrap_or(0) > 1 {
            let c = name_seen.entry(inst.part_name.clone()).or_insert(0);
            *c += 1;
            inst.part_name = format!("{}_{}", inst.part_name, *c);
        }
    }

    instances
}

fn extract_rrwt(ent: &StepEntity) -> Option<(usize, usize, usize)> {
    let rrwt_args = ent.sub_args("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")?;
    if let Some(rr_args) = ent.sub_args("REPRESENTATION_RELATIONSHIP") {
        // Complex entity: REPRESENTATION_RELATIONSHIP(name, desc, rep_1, rep_2)
        //                 + REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#idt)
        let r1 = rr_args.get(2)?.as_ref()?;
        let r2 = rr_args.get(3)?.as_ref()?;
        let idt = rrwt_args.first()?.as_ref()?;
        Some((r1, r2, idt))
    } else if rrwt_args.len() >= 5 {
        // Simple entity: REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(name, desc, rep_1, rep_2, #idt)
        let r1 = rrwt_args[2].as_ref()?;
        let r2 = rrwt_args[3].as_ref()?;
        let idt = rrwt_args[4].as_ref()?;
        Some((r1, r2, idt))
    } else {
        None
    }
}

fn choose_part_name(
    solid_name: &str,
    occ_hint: Option<&str>,
    prod_name: Option<&str>,
    rep_name: &str,
    fallback_name: &str,
    multi_solid: bool,
    solid_idx: usize,
) -> String {
    let clean_occ = occ_hint
        .map(str::trim)
        .filter(|s| !s.is_empty() && !is_generic_solid_name(s));
    let clean_prod = prod_name
        .map(str::trim)
        .filter(|s| !s.is_empty() && !is_generic_solid_name(s));
    let clean_solid = (!is_generic_solid_name(solid_name)).then_some(solid_name.trim());
    let clean_rep = (!is_generic_solid_name(rep_name)).then_some(rep_name.trim());

    if multi_solid {
        if let Some(s) = clean_solid {
            return s.to_string();
        }
        let base = clean_occ
            .or(clean_prod)
            .or(clean_rep)
            .unwrap_or(fallback_name);
        return format!("{base}_{}", solid_idx + 1);
    }

    // Single solid in representation:
    // Prefer occurrence name if distinct & meaningful, then solid name if meaningful, then product name, then rep name.
    if let Some(occ) = clean_occ {
        // If occ_name looks like a real component name (not a numeric ID or generic instance index)
        if !occ.chars().all(|c| c.is_ascii_digit()) {
            return occ.to_string();
        }
    }
    if let Some(p) = clean_prod {
        // If solid_name is meaningful and differs from generic boilerplate (e.g. our own export where PRODUCT is assembly title),
        // prefer solid_name only when it doesn't look like a SolidWorks feature name.
        if let Some(s) = clean_solid
            && s != p
            && !s.contains(' ')
        {
            return s.to_string();
        }
        return p.to_string();
    }
    if let Some(s) = clean_solid {
        return s.to_string();
    }
    if let Some(r) = clean_rep {
        return r.to_string();
    }
    fallback_name.to_string()
}
