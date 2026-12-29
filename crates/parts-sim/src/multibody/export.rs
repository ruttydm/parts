#![forbid(unsafe_code)]
//! Dynamics-only robot models at q = 0. No inferred collision shapes.
use super::featherstone::*;
use super::spatial::*;
use std::collections::BTreeSet;
use std::fmt::Write;

fn check(tree: &ArticulatedTree) -> Result<(), String> {
    tree.validate()?;
    // Common portable identifier subset, also excluding generated joint paths.
    let mut ids = BTreeSet::from(["world".to_string(), "__model__".to_string()]);
    for l in &tree.links {
        let name = &l.name;
        if name.is_empty()
            || name.starts_with(|c: char| c.is_ascii_digit())
            || !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
            || !ids.insert(name.clone())
            || !ids.insert(format!("j_{name}"))
        {
            return Err(format!("invalid or conflicting robot identifier {name:?}"));
        }
    }
    Ok(())
}
fn xyz([a, b, c]: Vector3) -> String {
    format!("{a} {b} {c}")
}
fn tuple([a, b, c]: Vector3) -> String {
    format!("({a}, {b}, {c})")
}
fn origins(tree: &ArticulatedTree) -> Vec<Vector3> {
    let mut result = Vec::new();
    for l in &tree.links {
        result.push(l.parent.map_or(l.offset_m, |p| plus(result[p], l.offset_m)));
    }
    result
}

pub fn export_mujoco_mjcf(tree: &ArticulatedTree) -> Result<String, String> {
    check(tree)?;
    let mut xml = format!(
        "<mujoco model=\"robot\">\n<compiler angle=\"radian\"/>\n<option gravity=\"{}\"/>\n<worldbody>\n",
        xyz(tree.gravity)
    );
    let mut motors = String::new();
    let mut children = vec![Vec::new(); tree.links.len() + 1];
    let world = tree.links.len();
    for (i, l) in tree.links.iter().enumerate() {
        children[l.parent.unwrap_or(world)].push(i)
    }
    let mut stack: Vec<_> = children[world].iter().rev().copied().map(Some).collect();
    while let Some(event) = stack.pop() {
        let Some(i) = event else {
            xml.push_str("</body>\n");
            continue;
        };
        let l = &tree.links[i];
        let name = &l.name;
        let m = l.inertia;
        let t = m.tensor;
        writeln!(xml, r#"<body name="{name}" pos="{}">"#, xyz(l.offset_m)).unwrap();
        writeln!(
            xml,
            r#"<inertial pos="{}" mass="{}" fullinertia="{} {} {} {} {} {}"/>"#,
            xyz(m.com_m),
            m.mass_kg,
            t[0][0],
            t[1][1],
            t[2][2],
            t[0][1],
            t[0][2],
            t[1][2]
        )
        .unwrap();
        if l.joint != JointModel::Fixed {
            let kind = if matches!(l.joint, JointModel::Revolute(_)) {
                "hinge"
            } else {
                "slide"
            };
            let travel = l.limits.map_or_else(String::new, |[lo, hi]| {
                format!(r#" limited="true" range="{lo} {hi}""#)
            });
            writeln!(xml,r#"<joint name="j_{name}" type="{kind}" axis="{}" damping="{}" frictionloss="{}"{travel}/>"#,xyz(l.joint.axis()),l.damping,l.friction).unwrap();
            let cap = l.effort_limit;
            writeln!(motors,r#"<motor name="motor_{name}" joint="j_{name}" ctrllimited="true" ctrlrange="-{cap} {cap}"/>"#).unwrap();
        }
        stack.push(None);
        stack.extend(children[i].iter().rev().copied().map(Some));
    }
    write!(
        xml,
        "</worldbody>\n<actuator>\n{motors}</actuator>\n</mujoco>\n"
    )
    .unwrap();
    Ok(xml)
}

pub fn export_ros2_sdf(tree: &ArticulatedTree) -> Result<String, String> {
    check(tree)?;
    let mut xml = String::from("<sdf version=\"1.10\">\n<model name=\"robot\">\n");
    let mut plugins = String::new();
    for (l, position) in tree.links.iter().zip(origins(tree)) {
        let name = &l.name;
        let parent = l.parent.map_or("world", |p| tree.links[p].name.as_str());
        let m = l.inertia;
        let t = m.tensor;
        writeln!(xml,r#"<link name="{name}"><pose>{} 0 0 0</pose>
<inertial><pose>{} 0 0 0</pose><mass>{}</mass>
<inertia><ixx>{}</ixx><iyy>{}</iyy><izz>{}</izz><ixy>{}</ixy><ixz>{}</ixz><iyz>{}</iyz></inertia></inertial></link>"#,xyz(position),xyz(m.com_m),m.mass_kg,t[0][0],t[1][1],t[2][2],t[0][1],t[0][2],t[1][2]).unwrap();
        let kind = match l.joint {
            JointModel::Revolute(_) => "revolute",
            JointModel::Prismatic(_) => "prismatic",
            JointModel::Fixed => "fixed",
        };
        writeln!(
            xml,
            r#"<joint name="j_{name}" type="{kind}"><parent>{parent}</parent><child>{name}</child>"#
        )
        .unwrap();
        if l.joint != JointModel::Fixed {
            write!(xml, "<axis><xyz>{}</xyz><limit>", xyz(l.joint.axis())).unwrap();
            if let Some([lo, hi]) = l.limits {
                write!(xml, "<lower>{lo}</lower><upper>{hi}</upper>").unwrap();
            }
            writeln!(xml,"<effort>{}</effort></limit><dynamics><damping>{}</damping><friction>{}</friction></dynamics></axis>",l.effort_limit,l.damping,l.friction).unwrap();
            writeln!(plugins,r#"<plugin filename="gz-sim-apply-joint-force-system" name="gz::sim::systems::ApplyJointForce"><joint_name>j_{name}</joint_name></plugin>"#).unwrap();
        }
        xml.push_str("</joint>\n");
    }
    write!(xml, "{plugins}</model>\n</sdf>\n").unwrap();
    Ok(xml)
}

type Quat = [f64; 4];
fn quat([w, x, y, z]: Quat) -> String {
    format!("({w}, {x}, {y}, {z})")
}
fn compose([a, b, c, d]: Quat, [w, x, y, z]: Quat) -> Quat {
    [
        a * w - b * x - c * y - d * z,
        a * x + b * w + c * z - d * y,
        a * y - b * z + c * w + d * x,
        a * z + b * y - c * x + d * w,
    ]
}
// USD represents the tensor as principal moments and an orientation.
// Jacobi similarity rotations preserve a right-handed eigenbasis even when
// the moments repeat. Accumulate rotations in scalar-first quaternion order.
fn principal(mut t: Matrix3) -> (Vector3, Quat) {
    let mut q = [1., 0., 0., 0.];
    for _ in 0..16 {
        for (i, j, k) in [(0, 1, 2), (1, 2, 0), (2, 0, 1)] {
            if t[i][j] == 0. {
                continue;
            }
            // Use the smaller rotation (|theta| <= pi/4). Swapping the
            // axes every sweep can cycle the same off-diagonal indefinitely.
            let delta = t[i][i] - t[j][j];
            let theta = 0.5 * (2. * t[i][j] / delta).atan();
            let (s, c) = theta.sin_cos();
            let mut r = [(theta / 2.).cos(), 0., 0., 0.];
            r[k + 1] = (theta / 2.).sin();
            q = compose(q, r);
            for row in &mut t {
                (row[i], row[j]) = (c * row[i] + s * row[j], -s * row[i] + c * row[j]);
            }
            for col in 0..3 {
                (t[i][col], t[j][col]) = (
                    c * t[i][col] + s * t[j][col],
                    -s * t[i][col] + c * t[j][col],
                );
            }
            t[i][j] = 0.;
            t[j][i] = 0.;
        }
    }
    ([t[0][0], t[1][1], t[2][2]], q)
}
// Both joint frames share the rotation taking local X to the physical axis.
fn joint_frame([x, y, z]: Vector3) -> Quat {
    let h = y.hypot(z);
    if h == 0. {
        return if x < 0. {
            [0., 0., 1., 0.]
        } else {
            [1., 0., 0., 0.]
        };
    }
    let (s, c) = (h.atan2(x) / 2.).sin_cos();
    [c, 0., -s * z / h, s * y / h]
}

pub fn export_isaac_usd(tree: &ArticulatedTree) -> Result<String, String> {
    check(tree)?;
    let mut usd = String::from(
        r#"#usda 1.0
(
    defaultPrim = "Robot"
    metersPerUnit = 1
    kilogramsPerUnit = 1
    upAxis = "Z"
)
def Xform "Robot" (
    prepend apiSchemas = ["PhysicsArticulationRootAPI"]
)
{
"#,
    );
    for (l, pos) in tree.links.iter().zip(origins(tree)) {
        let name = &l.name;
        let m = l.inertia;
        let (diagonal, rotation) = principal(m.tensor);
        writeln!(
            usd,
            r#"    def Xform "{name}" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
    )
    {{
        double3 xformOp:translate = {}
        uniform token[] xformOpOrder = ["xformOp:translate"]
        float physics:mass = {}
        point3f physics:centerOfMass = {}
        float3 physics:diagonalInertia = {}
        quatf physics:principalAxes = {}
    }}"#,
            tuple(pos),
            m.mass_kg,
            tuple(m.com_m),
            tuple(diagonal),
            quat(rotation)
        )
        .unwrap();
        let (kind, drive, factor) = match l.joint {
            JointModel::Revolute(_) => ("Revolute", "angular", 180. / std::f64::consts::PI),
            JointModel::Prismatic(_) => ("Prismatic", "linear", 1.),
            JointModel::Fixed => ("Fixed", "", 1.),
        };
        write!(usd, r#"    def Physics{kind}Joint "j_{name}""#).unwrap();
        if !drive.is_empty() {
            write!(
                usd,
                r#" (
        prepend apiSchemas = ["PhysicsDriveAPI:{drive}"]
    )"#
            )
            .unwrap();
        }
        usd.push_str("\n    {\n");
        if let Some(p) = l.parent {
            writeln!(
                usd,
                "        rel physics:body0 = </Robot/{}>",
                tree.links[p].name
            )
            .unwrap();
        }
        writeln!(
            usd,
            "        rel physics:body1 = </Robot/{name}>\n        point3f physics:localPos0 = {}",
            tuple(l.offset_m)
        )
        .unwrap();
        if !drive.is_empty() {
            let frame = quat(joint_frame(l.joint.axis()));
            writeln!(
                usd,
                r#"        uniform token physics:axis = "X"
        quatf physics:localRot0 = {frame}
        quatf physics:localRot1 = {frame}
        float drive:{drive}:physics:maxForce = {}
        float drive:{drive}:physics:damping = {}"#,
                l.effort_limit,
                l.damping / factor
            )
            .unwrap();
            if let Some([lo, hi]) = l.limits {
                writeln!(
                    usd,
                    "        float physics:lowerLimit = {}\n        float physics:upperLimit = {}",
                    lo * factor,
                    hi * factor
                )
                .unwrap();
            }
        }
        usd.push_str("    }\n");
    }
    usd.push_str("}\n");
    Ok(usd)
}
