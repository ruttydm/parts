#![forbid(unsafe_code)]
//! Injection tooling and subtractive manufacturing adapters.
use super::{V4Args, V4Output, V4Result, declarations, write_output_file};
use parts_fab::*;
use parts_geom::{SceneMesh, ThreadSpec, Vec3};
use parts_lang::{PartDoc, V4MustRule};
use serde_json::json;
use std::path::Path;

fn mold_spec(args: &V4Args, doc: &PartDoc) -> Result<MoldBlockSpec, String> {
    let d = declarations(doc)?;
    let mold = d.mold.as_ref();
    let polymer = args
        .get("--polymer")
        .or_else(|| mold?.polymer.as_deref())
        .unwrap_or("abs");
    let steel = args
        .get("--steel")
        .or_else(|| mold?.steel.as_deref())
        .unwrap_or("p20");
    let mut draft = args.number(
        "--min-draft",
        mold.and_then(|m| m.min_draft_deg).unwrap_or(1.5),
    )?;
    for rule in d.must_rules {
        if let V4MustRule::Draft { min_deg } = rule {
            draft = draft.max(min_deg)
        }
    }
    let pull = match mold.and_then(|m| m.pull.as_deref()) {
        None => None,
        Some(s) => Some(match s.to_ascii_uppercase().as_str() {
            "X" | "+X" => Vec3::X,
            "Y" | "+Y" => Vec3::Y,
            "Z" | "+Z" => Vec3::Z,
            "-X" => Vec3::X.scale(-1.),
            "-Y" => Vec3::Y.scale(-1.),
            "-Z" => Vec3::Z.scale(-1.),
            _ => return Err(format!("invalid mold pull {s}")),
        }),
    };
    Ok(MoldBlockSpec {
        polymer: match polymer.to_ascii_uppercase().as_str() {
            "ABS" => MoldPolymer::ABS,
            "PC" => MoldPolymer::PC,
            "PA66" => MoldPolymer::PA66,
            "PP" => MoldPolymer::PP,
            "POM" => MoldPolymer::POM,
            "TPU" => MoldPolymer::TPU,
            _ => return Err(format!("unknown --polymer {polymer}")),
        },
        steel: match steel.to_ascii_uppercase().as_str() {
            "P20" => MoldSteel::P20,
            "H13" => MoldSteel::H13,
            "7075" | "7075-T6" => MoldSteel::Al7075T6,
            _ => return Err(format!("unknown --steel {steel}")),
        },
        pull,
        min_draft_deg: Some(draft as f32),
        ..Default::default()
    })
}

pub(crate) fn mold_preview(doc: &PartDoc, mesh: &SceneMesh) -> Result<MoldToolingResult, String> {
    compile_injection_mold(mesh, &mold_spec(&V4Args::default(), doc)?)
}

pub(super) fn mold(args: &V4Args, doc: &PartDoc, mesh: &SceneMesh) -> V4Result {
    let spec = mold_spec(args, doc)?;
    // The compiler runs the draft audit and flow solver on the selected component.
    // Its stock-aware cooling route also reserves the sprue, unlike the free route.
    let r = compile_injection_mold(mesh, &spec)?;
    let free = plan_conformal_cooling(
        mesh,
        &r.parting,
        spec.cooling_diameter_mm,
        spec.conformal,
        r.fill.nominal_wall_mm,
        spec.polymer,
    )?;
    let failed =
        r.audit.diagnostics.iter().any(|d| d.contains("#DRAFT!")) || r.fill.fill_fraction < 1.;
    let f = &r.fill;
    let data = json!({
        "passed":!failed,"polymer":spec.polymer,"steel":spec.steel,"part_id":r.parting.part_id,
        "pull":r.parting.pull,"gate":r.gate,"sprue":r.sprue,"cavities":1,
        "audit":r.audit,"diagnostics":r.audit.diagnostics,
        "cooling":r.cooling,"unconstrained_cooling_time_s":free.cooling_time_s,
        "fill":{"fill_time_s":f.fill_time_s,"fill_fraction":f.fill_fraction,"pressure_mpa":f.pressure_mpa,
        "clamping_tonnes":f.clamping_tonnes,"air_traps":f.air_traps.len(),"weld_lines":f.weld_lines.len()},
        "core_watertight":r.core_block.watertight,"cavity_watertight":r.cavity_block.watertight,
        "out_dir":args.get("--out-dir")
    });
    if let Some(dir) = args.get("--out-dir") {
        let dir = Path::new(dir);
        for (name, block) in [("core", &r.core_block), ("cavity", &r.cavity_block)] {
            for fmt in ["stl", "step"] {
                crate::state::export_mesh_to_path(block, fmt, &dir.join(format!("{name}.{fmt}")))?;
            }
        }
        write_output_file(
            &dir.join("report.json"),
            serde_json::to_string_pretty(&data)
                .map_err(|e| e.to_string())?
                .as_bytes(),
        )?;
    }
    let text = format!(
        "{:?} / {:?}   fill {:.2}% in {:.3} s   cooling {:.2} s   {:.1} t\n{}",
        spec.polymer,
        spec.steel,
        100. * f.fill_fraction,
        f.fill_time_s,
        r.cooling.cooling_time_s,
        f.clamping_tonnes,
        r.audit.diagnostics.join("\n")
    );
    Ok(V4Output::new(data, text, failed))
}

pub(super) fn cam5x(args: &V4Args, mesh: &SceneMesh) -> V4Result {
    let opt = Cam5xOptions {
        strategy: match args.get("--mode").unwrap_or("swarf") {
            "swarf" => FiveAxisStrategy::Swarf,
            "flowline" => FiveAxisStrategy::Flowline,
            s => return Err(format!("unknown --mode {s}")),
        },
        layout: match args.get("--machine").unwrap_or("ac") {
            "ac" => RotaryLayout::AcTrunnion,
            "bc" => RotaryLayout::BcHeadTable,
            s => return Err(format!("unknown --machine {s}")),
        },
        ..Default::default()
    };
    let mut path = plan_5axis_cam(mesh, &opt)?;
    // Recheck the resolved path against the complete assembly, including fixtures.
    path.collisions = check_5axis_holder_collisions(mesh, &path.points, &opt.holder)?;
    let failed = !path.collisions.is_empty();
    args.write("--out", &path.gcode)?;
    let mut text = if let Some(out) = args.get("--out") {
        format!("{} poses written to {out}", path.points.len())
    } else {
        path.gcode.clone()
    };
    if failed {
        text.push_str(&format!(
            "\n{} collisions, first {}",
            path.collisions.len(),
            path.collisions[0].diagnostic
        ))
    }
    Ok(V4Output::new(
        json!({"strategy":path.strategy,"layout":path.layout,"poses":path.points.len(),
        "collisions":path.collisions,"passed":!failed,"gcode":path.gcode,"out":args.get("--out")}),
        text,
        failed,
    ))
}

pub(super) fn lathe(args: &V4Args, mesh: &SceneMesh) -> V4Result {
    let mut opt = LatheOptions {
        post: match args.get("--post").unwrap_or("fanuc") {
            "fanuc" => CncPostProcessor::Fanuc,
            "haas" => CncPostProcessor::HaasNgc,
            "linuxcnc" => CncPostProcessor::LinuxCnc,
            s => return Err(format!("unknown --post {s}")),
        },
        ..Default::default()
    };
    if let Some(thread) = args.get("--thread") {
        let (dia, pitch) = thread
            .strip_prefix('M')
            .and_then(|s| s.split_once('x'))
            .ok_or("expected --thread M10x1.5")?;
        let mm = |s: &str| {
            s.parse::<f32>()
                .ok()
                .filter(|v| v.is_finite() && *v > 0.)
                .ok_or("invalid metric thread")
        };
        // Use the front land only. The planner verifies diameter and runout.
        let profile = plan_cnc_lathe(mesh, &opt)?;
        let length = -profile.outer_rz.get(1).ok_or("missing front land")?[0];
        opt.threads
            .push(ThreadSpec::external_metric(mm(dia)?, mm(pitch)?, length));
    }
    let program = plan_cnc_lathe(mesh, &opt)?;
    args.write("--out", &program.gcode)?;
    let text = args.get("--out").map_or_else(
        || program.gcode.clone(),
        |p| format!("Cycle {:.2} s   {p}", program.cycle_time_s),
    );
    Ok(V4Output::new(json!(program), text, false))
}
