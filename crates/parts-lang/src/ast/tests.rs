//! Regression checks for declarations in multi-file programs.

use crate::{modules, parse_parts, resolve_project_imports};
use std::path::Path;

#[test]
fn rover_gears_are_printed_and_carrier_is_machined() {
    let path = Path::new("../../samples/rover-actuator/rover-actuator.parts");
    let source = std::fs::read_to_string(path).unwrap();
    let doc = parse_parts(&source, Some(path)).unwrap();
    let project = resolve_project_imports(path, &doc).unwrap();
    let stage = &project.modules["stage"];
    let (program, _) = modules::parse(&stage.source, false, &stage.current_params()).unwrap();
    for (name, process) in [
        ("sun", "print"),
        ("planet", "print"),
        ("journal", "cnc"),
        ("output_flange", "cnc"),
    ] {
        let part = program.parts.iter().find(|p| p.name == name).unwrap();
        assert_eq!(part.process.as_deref(), Some(process), "{name}");
    }

    // CNC classification also uses the material of each resolved instance.
    for (name, material) in [
        ("stage.sun", "PA12-CF"),
        ("stage.planet_0", "PA12-CF"),
        ("stage.planet_1", "PA12-CF"),
        ("stage.planet_2", "PA12-CF"),
        ("stage.journal", "6061-T6 Aluminum"),
        ("stage.output_flange", "6061-T6 Aluminum"),
        ("cnc_housing", "6061-T6 Aluminum"),
    ] {
        let part = project.mesh.parts.iter().find(|p| p.name == name).unwrap();
        assert_eq!(part.material, material, "{name}");
    }
}
