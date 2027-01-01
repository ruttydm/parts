#![forbid(unsafe_code)]

//! Offline CLI & diagnostic schema (`parts schema`) and verified `.parts` project scaffolding
//! (`parts init`).

use super::output::{
    self, emit_cli_error, emit_json, emit_load_error, emit_usage_error, outln, shell_quote_arg,
    suggest_closest,
};
use serde::Serialize;
use serde_json::json;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

// ============================================================================
// 3. `parts schema`
// ============================================================================

#[derive(Debug, Clone, Serialize)]
struct SchemaFlag {
    flag: &'static str,
    description: &'static str,
}

#[derive(Debug, Clone, Serialize)]
struct SchemaCommand {
    name: &'static str,
    group: &'static str,
    summary: &'static str,
    synopsis: &'static str,
    flags: Vec<SchemaFlag>,
    exit_codes: BTreeMap<&'static str, &'static str>,
    json_fields: Vec<&'static str>,
    examples: Vec<&'static str>,
}

#[derive(Debug, Clone, Serialize)]
struct SchemaDiagnostic {
    code: &'static str,
    category: &'static str,
    meaning: &'static str,
    recovery: &'static str,
}

fn exit_map_check() -> BTreeMap<&'static str, &'static str> {
    BTreeMap::from([
        ("0", "all checks/proofs passed"),
        ("1", "one or more physical proof or strict warning failures"),
        ("2", "usage, syntax, I/O, or runtime error"),
    ])
}

fn exit_map_standard() -> BTreeMap<&'static str, &'static str> {
    BTreeMap::from([
        ("0", "command completed successfully"),
        ("1", "domain lookup or verification failed"),
        ("2", "usage, syntax, I/O, or runtime error"),
    ])
}

fn all_schema_commands() -> Vec<SchemaCommand> {
    let mut commands = vec![
        // Review & Inspect
        SchemaCommand {
            name: "review",
            group: "Review & Inspect",
            summary: "One-shot agent engineering briefing combining pins, checks, params, git diff, adjoint sensitivity levers, and next_actions.",
            synopsis: "parts review <file> [--cal <cal.toml>] [--strict] [--param k=v ...] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--cal <path>",
                    description: "Dated printer calibration TOML profile",
                },
                SchemaFlag {
                    flag: "--strict",
                    description: "Exit 1 on warnings in addition to failures",
                },
                SchemaFlag {
                    flag: "--param k=v",
                    description: "Temporary non-destructive parameter override",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit machine-readable JSON review payload",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "ok",
                "file",
                "title",
                "material",
                "passed",
                "pass_count",
                "warn_count",
                "fail_count",
                "summary",
                "pins",
                "issues",
                "params",
                "diff",
                "levers",
                "next_actions",
            ],
            examples: vec!["parts review samples/bearing-block.parts --json"],
        },
        SchemaCommand {
            name: "inspect",
            group: "Review & Inspect",
            summary: "Inspect exact named semantic faces, bores, bounding box, mass, parts, and recognized CAD features.",
            synopsis: "parts inspect <file> [face] [--features] [--param k=v ...] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--features",
                    description: "Run automatic mechanical feature recognition",
                },
                SchemaFlag {
                    flag: "--param k=v",
                    description: "Override bounded parameter (repeatable)",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit JSON summary or single-face metadata",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec![
                "name",
                "title",
                "watertight",
                "total_mass_g",
                "bounds_mm",
                "part_count",
                "face_count",
                "faces",
                "recognized_features",
            ],
            examples: vec![
                "parts inspect bearing-block --json",
                "parts inspect bearing-block housing.seat --json",
            ],
        },
        SchemaCommand {
            name: "measure",
            group: "Review & Inspect",
            summary: "Measure exact 3D plane/cylinder/surface distance, pitch, coaxiality, and wall clearance between two semantic faces.",
            synopsis: "parts measure <file> <face_a> <face_b> [-o <measure.png>] [--views iso|quad] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "-o <png>",
                    description: "Render amber 3D caliper dimension overlay PNG",
                },
                SchemaFlag {
                    flag: "--views <preset>",
                    description: "Camera preset (iso|quad|front|right|top)",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit exact measurement JSON",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec![
                "face_a",
                "face_b",
                "kind",
                "primary_mm",
                "primary_label",
                "angle_deg",
                "wall_clearance_mm",
                "min_surface_gap_mm",
                "summary",
                "agent_snippet",
            ],
            examples: vec![
                "parts measure bearing-block housing.mounts[left] housing.mounts[right] --json",
            ],
        },
        SchemaCommand {
            name: "diff",
            group: "Review & Inspect",
            summary: "Compute 3D spatial face/bore/volume/mass diff against a baseline file, Git HEAD, or default parameters.",
            synopsis: "parts diff <file> [--against <baseline|HEAD>] [--param k=v ...] [-o <diff.png>] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--against <ref>",
                    description: "Baseline file path or `HEAD`",
                },
                SchemaFlag {
                    flag: "-o <png>",
                    description: "Render green/red/amber spatial diff PNG",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit volumetric IoU, bore drifts, and face lists",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec![
                "file",
                "baseline",
                "volumetric_iou",
                "volume_delta_mm3",
                "mass_delta_g",
                "bbox_delta_mm",
                "shifted_faces",
                "bore_drifts",
            ],
            examples: vec!["parts diff samples/bearing-block.parts --against HEAD --json"],
        },
        SchemaCommand {
            name: "notes",
            group: "Review & Inspect",
            summary: "Read named-face 3D viewport review pins from the sidecar `<stem>.view.toml` file.",
            synopsis: "parts notes <file> [--json]",
            flags: vec![SchemaFlag {
                flag: "--json",
                description: "Emit review pins array as JSON",
            }],
            exit_codes: exit_map_standard(),
            json_fields: vec!["file", "title", "pins"],
            examples: vec!["parts notes samples/bearing-block.parts --json"],
        },
        SchemaCommand {
            name: "board",
            group: "Review & Inspect",
            summary: "Inspect KiCad `.kicad_pcb` or `.parts` `board` declarations, port cutouts, thermal ICs, and `#CREEPAGE!` compliance.",
            synopsis: "parts board <file> [--min-creepage 2.5] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--min-creepage <mm>",
                    description: "Minimum HV creepage clearance in mm",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit ECAD inspection report JSON",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec!["passed", "boards"],
            examples: vec!["parts board samples/rover-actuator/rover-actuator.parts --json"],
        },
        SchemaCommand {
            name: "harness",
            group: "Review & Inspect",
            summary: "Evaluate 3D routed wire harnesses (`#BEND!`, obstacle clearance) and export cut-list CSV.",
            synopsis: "parts harness <file> [--cut-list <wires.csv>] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--cut-list <csv>",
                    description: "Write wire harness cut-list CSV",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit wire lengths, bend radii, and BOM JSON",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "all_ok",
                "wire_count",
                "total_length_mm",
                "total_mass_g",
                "wires",
                "bom",
            ],
            examples: vec!["parts harness samples/rover-actuator/rover-actuator.parts --json"],
        },
        SchemaCommand {
            name: "decompile",
            group: "Review & Inspect",
            summary: "Decompile external STEP AP214/AP242 geometry into clean parametric `.parts 3` source.",
            synopsis: "parts decompile <file.step> [-o <out.parts>] [--title <name>] [--material <mat>] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "-o <path>",
                    description: "Write generated `.parts` source to disk",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit recognized features and verified compile status",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "file",
                "verified_compile",
                "envelope_mm",
                "recognized_features",
                "bores",
                "bosses",
                "pockets",
                "param_count",
                "source",
            ],
            examples: vec!["parts decompile bracket.step -o bracket.parts --json"],
        },
        // Safe Param Edits
        SchemaCommand {
            name: "set",
            group: "Safe Param Edits",
            summary: "Deterministically rewrite one or more `.parts` parameters with `#REF!`, `#UNIT!`, and `#RANGE!` validation (preserving comments).",
            synopsis: "parts set <file> name=value [name2=value2 ...] [--force] [--check] [--cal <cal.toml>] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--force",
                    description: "Allow values outside declared `in min..max` range",
                },
                SchemaFlag {
                    flag: "--check",
                    description: "Run `parts check` before & after and report deltas",
                },
                SchemaFlag {
                    flag: "--cal <path>",
                    description: "Calibration profile used with `--check`",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit structured JSON change & proof delta report",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "ok",
                "file",
                "forced",
                "changes",
                "checked",
                "before_passed",
                "after_passed",
                "before_fail_count",
                "after_fail_count",
                "mass_before_g",
                "mass_after_g",
                "next_actions",
            ],
            examples: vec!["parts set bracket.parts wall=5.5mm pitch=56mm --check --json"],
        },
        SchemaCommand {
            name: "init",
            group: "Safe Param Edits",
            summary: "Scaffold a clean, idiomatic, compiling `.parts` template that passes `parts check` out of the box.",
            synopsis: "parts init <path.parts> [--template bracket|enclosure|mechanism|cnc|mechatronic] [--force] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--template <name>",
                    description: "Template: bracket (default), enclosure, mechanism, cnc, mechatronic",
                },
                SchemaFlag {
                    flag: "--force",
                    description: "Overwrite an existing file",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit created path, template, and next_actions JSON",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec!["ok", "file", "template", "title", "params", "next_actions"],
            examples: vec!["parts init mount.parts --template bracket --json"],
        },
        // Verify & Simulate
        SchemaCommand {
            name: "check",
            group: "Verify & Simulate",
            summary: "Compile a `.parts` model and evaluate calibrated physical proofs (`#SOLID!`, `#FIT!`, `#CAL!`, `#WALL!`, `#CLASH!`, `#OVERHANG!`, ...).",
            synopsis: "parts check <file> [--strict] [--cal <cal.toml>] [--require-exact] [--param k=v ...] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--strict",
                    description: "Treat warnings as check failures (exit 1)",
                },
                SchemaFlag {
                    flag: "--cal <path>",
                    description: "Dated printer calibration TOML",
                },
                SchemaFlag {
                    flag: "--require-exact",
                    description: "Fail `#APPROX!` if any mesh solid lacks exact B-rep provenance",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit full ProofReport JSON",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "model_name",
                "passed",
                "pass_count",
                "warn_count",
                "fail_count",
                "checks",
                "watertight",
                "clash_count",
            ],
            examples: vec!["parts check samples/bearing-block.parts --strict --json"],
        },
        SchemaCommand {
            name: "try",
            group: "Verify & Simulate",
            summary: "Run orthotropic H8 FEA, XPBD mechanism kinematics, adjoint gradients, thermal CHT, LBM CFD, magnetics, modal, drop, Monte Carlo, and warp physics.",
            synopsis: "parts try <file> [--fea] [--gradients] [--thermal] [--cfd] [--modal] [--magnet] [--drop <m>] [--montecarlo <N>] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--fea",
                    description: "Run linear orthotropic H8 FEA",
                },
                SchemaFlag {
                    flag: "--gradients",
                    description: "Compute adjoint parametric sensitivities (dSF/dp, dMass/dp)",
                },
                SchemaFlag {
                    flag: "--thermal / --cfd",
                    description: "Run 3D CHT thermal and D3Q19 LBM CFD",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit simulation metrics JSON",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec!["passed", "fea", "gradients", "thermal", "cfd", "modal"],
            examples: vec!["parts try bearing-block --fea --gradients --json"],
        },
        SchemaCommand {
            name: "optimize",
            group: "Verify & Simulate",
            summary: "Run overhang- or CNC-aware SIMP topology and graded-infill optimization.",
            synopsis: "parts optimize <file> [--vol-frac 0.45] [--overhang 45|--cnc-3axis|--free] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--vol-frac <f>",
                    description: "Target solid volume fraction (0.15..0.90)",
                },
                SchemaFlag {
                    flag: "--overhang <deg>",
                    description: "Self-supporting overhang angle filter",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit SIMP optimization report JSON",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec![
                "achieved_vol_frac",
                "compliance_reduction_pct",
                "recommendations",
            ],
            examples: vec!["parts optimize bearing-block --vol-frac 0.45 --json"],
        },
        SchemaCommand {
            name: "solve",
            group: "Verify & Simulate",
            summary: "Autonomously optimize bounded `.parts` parameters against declared `must` proofs and mass/cost/SF objectives.",
            synopsis: "parts solve <file> [--objective mass|cost|sf|balanced] [--max-evals N] [--write] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--objective <obj>",
                    description: "mass | cost | sf | balanced",
                },
                SchemaFlag {
                    flag: "--write",
                    description: "Write winning parameters back into `<file>`",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit Pareto frontier and best_param_map JSON",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "converged",
                "best_param_map",
                "mass_delta_pct",
                "sf_delta_pct",
                "pareto_frontier",
            ],
            examples: vec!["parts solve bearing-block --objective balanced --json"],
        },
        SchemaCommand {
            name: "cnc",
            group: "Verify & Simulate",
            summary: "Evaluate 3-axis / 3+2 / 5-axis CNC tool accessibility, corner radii, pocket L/D reach, and ISO 286 fits.",
            synopsis: "parts cnc <file> [--mode 3axis|3plus2|5axis] [--material al6061|...] [--tool-d 3.0] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--mode <m>",
                    description: "3axis | 3axis-flip | 3plus2 | 5axis",
                },
                SchemaFlag {
                    flag: "--material <mat>",
                    description: "al6061 | al7075 | ss304 | steel1018 | brass360 | delrin",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit CNC DFM findings JSON",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec!["passed", "findings", "fits"],
            examples: vec!["parts cnc servo-bracket --mode 3plus2 --json"],
        },
        SchemaCommand {
            name: "fit",
            group: "Verify & Simulate",
            summary: "Compute exact ISO 286-1/2 hole/shaft tolerance limits, clearance/interference class, and measured verdicts.",
            synopsis: "parts fit <nominal_mm> <spec> [--hole <mm>] [--shaft <mm>] [--json]",
            flags: vec![SchemaFlag {
                flag: "--json",
                description: "Emit ISO 286 tolerance limits JSON",
            }],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "nominal_mm",
                "spec",
                "fit_class",
                "min_clearance_um",
                "max_clearance_um",
            ],
            examples: vec!["parts fit 20 H7/g6 --json"],
        },
        SchemaCommand {
            name: "calibrate",
            group: "Verify & Simulate",
            summary: "Generate dated metrology or spool-strength coupons, record caliper measurements, or inspect active calibration profiles.",
            synopsis: "parts calibrate generate|record|show|strength [options]",
            flags: vec![SchemaFlag {
                flag: "--json",
                description: "Emit calibration profile JSON",
            }],
            exit_codes: exit_map_standard(),
            json_fields: vec![
                "printer",
                "material",
                "vertical_bore",
                "horizontal_bore",
                "calibrated_date",
            ],
            examples: vec![
                "parts calibrate show --json",
                "parts calibrate generate --format 3mf -o coupon.3mf",
            ],
        },
        // Fabricate & Export
        SchemaCommand {
            name: "build",
            group: "Fabricate & Export",
            summary: "Export exact CAD/manufacturing artifacts (STEP AP214/AP242, 3MF, STL, DXF, Cut PDF, Shop Drawing, URDF, CAM).",
            synopsis: "parts build <file> --format step|ap242|3mf|stl|dxf|cut-pdf|drawing|urdf|cam [-o <out>]",
            flags: vec![
                SchemaFlag {
                    flag: "--format <fmt>",
                    description: "Target manufacturing format",
                },
                SchemaFlag {
                    flag: "-o <path>",
                    description: "Output file or directory path",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec!["out", "format"],
            examples: vec!["parts build bearing-block --format step -o bearing-block.step"],
        },
        SchemaCommand {
            name: "drawing",
            group: "Fabricate & Export",
            summary: "Generate an ISO 128 / ASME Y14.5 2D dimensioned multi-view shop drawing PDF with hidden-line removal and GD&T.",
            synopsis: "parts drawing <file> [--paper a3|a4] [--projection third|first] [-o <sheet.pdf>] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--paper a3|a4",
                    description: "Sheet size (default: a3)",
                },
                SchemaFlag {
                    flag: "-o <pdf>",
                    description: "Output PDF path",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit drawing stats JSON",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec!["out", "paper", "projection", "dimension_count"],
            examples: vec!["parts drawing bearing-block -o bearing-block.pdf --json"],
        },
        SchemaCommand {
            name: "cam",
            group: "Fabricate & Export",
            summary: "Plan CNC CAM toolpaths, verify dexel gouge/clamp collisions and Altintas-Budak milling chatter, and export G-code.",
            synopsis: "parts cam <file> [--post grbl|linuxcnc|haas|fanuc] [--step 0.65] [--out <file.nc>] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--post <post>",
                    description: "grbl | linuxcnc | haas | fanuc",
                },
                SchemaFlag {
                    flag: "--out <nc>",
                    description: "Write CNC G-code file",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit CAM operations, gouge/clamp, and chatter JSON",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "passed",
                "gouge_count",
                "clamp_collisions",
                "operations",
                "milling_physics",
            ],
            examples: vec!["parts cam servo-bracket --post grbl --json"],
        },
        SchemaCommand {
            name: "slice",
            group: "Fabricate & Export",
            summary: "Slice printable parts to Bambu/Klipper G-code with bore compensation, gyroid infill, tree supports, scarf seams, and pre-warp.",
            synopsis: "parts slice <file> [--infill gyroid|grid] [--support-style tree] [--seam-style scarf] [-o <out.gcode>] [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "-o <gcode>",
                    description: "Output G-code path",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Emit print time, mass, and G-code oracle JSON",
                },
            ],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "layer_count",
                "filament_grams",
                "estimated_time_min",
                "oracle_passed",
            ],
            examples: vec!["parts slice bearing-block --infill gyroid --json"],
        },
        SchemaCommand {
            name: "unfold",
            group: "Fabricate & Export",
            summary: "Unfold sheet-metal flat patterns with K-factor bend deduction and export AutoCAD DXF R12 / 1:1 Cut PDF.",
            synopsis: "parts unfold <file> [--format dxf|pdf|both] [-o <out>] [--json]",
            flags: vec![SchemaFlag {
                flag: "--json",
                description: "Emit flat pattern dimensions and bend table JSON",
            }],
            exit_codes: exit_map_check(),
            json_fields: vec![
                "flat_width_mm",
                "flat_height_mm",
                "bend_allowance_mm",
                "outputs",
            ],
            examples: vec!["parts unfold servo-bracket --json"],
        },
        SchemaCommand {
            name: "urdf",
            group: "Fabricate & Export",
            summary: "Export URDF robotics description with exact link inertial tensors, joints, and collision/visual meshes.",
            synopsis: "parts urdf <file> [-o <dir>] [--json]",
            flags: vec![SchemaFlag {
                flag: "--json",
                description: "Emit URDF link/joint manifest JSON",
            }],
            exit_codes: exit_map_standard(),
            json_fields: vec!["out_dir", "links", "joints"],
            examples: vec!["parts urdf servo-bracket -o urdf_out --json"],
        },
        SchemaCommand {
            name: "guide",
            group: "Fabricate & Export",
            summary: "Generate illustrated step-by-step assembly instructions in Markdown or PDF.",
            synopsis: "parts guide <file> [--format md|pdf] [-o <path>]",
            flags: vec![SchemaFlag {
                flag: "--format md|pdf",
                description: "Output guide format",
            }],
            exit_codes: exit_map_standard(),
            json_fields: vec![],
            examples: vec!["parts guide bearing-block --format md -o guide.md"],
        },
        SchemaCommand {
            name: "bom",
            group: "Fabricate & Export",
            summary: "Generate bill of materials (printed parts + bought SKUs + estimated costs) in TOML, CSV, or Markdown.",
            synopsis: "parts bom <file> [--format toml|csv|md] [-o <path>]",
            flags: vec![SchemaFlag {
                flag: "--format toml|csv|md",
                description: "BOM output format",
            }],
            exit_codes: exit_map_standard(),
            json_fields: vec![],
            examples: vec!["parts bom bearing-block --format md"],
        },
        SchemaCommand {
            name: "dispatch",
            group: "Fabricate & Export",
            summary: "Slice and dispatch a print job to a Bambu Lab or Klipper/Moonraker printer (supports `--dry-run`).",
            synopsis: "parts dispatch <file> (--bambu ... | --klipper ...) [--dry-run] [--json]",
            flags: vec![SchemaFlag {
                flag: "--dry-run",
                description: "Validate and slice without transmitting",
            }],
            exit_codes: exit_map_standard(),
            json_fields: vec!["dry_run", "target", "status"],
            examples: vec![
                "parts dispatch bearing-block --klipper http://printer.local --dry-run --json",
            ],
        },
        SchemaCommand {
            name: "bundle",
            group: "Fabricate & Export",
            summary: "Package a release directory with STEP, 3MF, G-code, BOM, proof report, and calibration provenance.",
            synopsis: "parts bundle <file> [-o <out_dir>] [--json]",
            flags: vec![SchemaFlag {
                flag: "--json",
                description: "Emit release bundle manifest JSON",
            }],
            exit_codes: exit_map_check(),
            json_fields: vec!["out_dir", "files", "passed"],
            examples: vec!["parts bundle bearing-block -o dist/ --json"],
        },
        SchemaCommand {
            name: "packs",
            group: "Fabricate & Export",
            summary: "List installed hardware and module packs available to `use pack \"...\"`.",
            synopsis: "parts packs [--dir <path>] [--json]",
            flags: vec![SchemaFlag {
                flag: "--json",
                description: "Emit discovered packs JSON",
            }],
            exit_codes: exit_map_standard(),
            json_fields: vec!["packs"],
            examples: vec!["parts packs --json"],
        },
        // Agent & Studio
        SchemaCommand {
            name: "schema",
            group: "Agent & Studio",
            summary: "Offline self-describing catalog of every CLI verb, flag, exit code, JSON field, and physical diagnostic code.",
            synopsis: "parts schema [command] [--json]",
            flags: vec![SchemaFlag {
                flag: "--json",
                description: "Emit structured JSON schema",
            }],
            exit_codes: exit_map_standard(),
            json_fields: vec![
                "ok",
                "version",
                "env_vars",
                "commands",
                "diagnostics",
                "cli_error_codes",
            ],
            examples: vec!["parts schema --json", "parts schema set --json"],
        },
        SchemaCommand {
            name: "render",
            group: "Agent & Studio",
            summary: "Render headless wgpu PNGs (single or 2x2 quad, DFM, spatial diff, FEA, thermal, flow, modal, topo, CAM sim, caliper).",
            synopsis: "parts render <file> [--views iso|quad] [--changes] [--dfm] [--fea] -o <out.png>",
            flags: vec![
                SchemaFlag {
                    flag: "--overlay",
                    description: "compliance | corrosion | metal-fab | buckle | tribology | radiation | magneto",
                },
                SchemaFlag {
                    flag: "--views <preset>",
                    description: "iso | front | right | top | quad",
                },
                SchemaFlag {
                    flag: "--changes / --dfm / --fea",
                    description: "Visual verification overlays",
                },
                SchemaFlag {
                    flag: "-o <png>",
                    description: "Output PNG path",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec![],
            examples: vec!["parts render bearing-block --views quad --changes -o diff.png"],
        },
        SchemaCommand {
            name: "hand",
            group: "Agent & Studio",
            summary: "Inspect Holos, verify gesture models or change hand tracking mode.",
            synopsis: "parts hand status | setup [--dir <path>] | mode <spatial|desktop|off> [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--dir <path>",
                    description: "Check this model directory and print missing download commands",
                },
                SchemaFlag {
                    flag: "--json",
                    description: "Structured output",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec![
                "socket",
                "available",
                "connected",
                "hands",
                "models",
                "models_verified",
            ],
            examples: vec![
                "parts hand status --json",
                "parts hand setup",
                "parts hand mode off",
            ],
        },
        SchemaCommand {
            name: "xr",
            group: "Agent & Studio",
            summary: "Inspect Holos glasses and relative pose or recenter the origin.",
            synopsis: "parts xr status | recenter [--json]",
            flags: vec![SchemaFlag {
                flag: "--json",
                description: "Structured output",
            }],
            exit_codes: exit_map_standard(),
            json_fields: vec!["socket", "available", "connected", "device", "worn", "pose"],
            examples: vec!["parts xr status --json", "parts xr recenter"],
        },
        SchemaCommand {
            name: "snap",
            group: "Agent & Studio",
            summary: "Capture a headless full-window Studio UI screenshot (View, Code, Try It, or Build It tab).",
            synopsis: "parts snap [file] [--hand-demo] [--tab view|code|try|build] [--theme <preset>] -o <app.png>",
            flags: vec![
                SchemaFlag {
                    flag: "--overlay",
                    description: "compliance | corrosion | metal-fab | buckle | tribology | radiation | magneto",
                },
                SchemaFlag {
                    flag: "--hand-demo",
                    description: "Use a synthetic 21-joint pinch pose without a camera",
                },
                SchemaFlag {
                    flag: "--tab <tab>",
                    description: "view | code | try | build",
                },
                SchemaFlag {
                    flag: "-o <png>",
                    description: "Output screenshot PNG path",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec![],
            examples: vec!["parts snap bearing-block --tab view -o app.png"],
        },
        SchemaCommand {
            name: "skill",
            group: "Agent & Studio",
            summary: "Install, print, or measure the compact <2,000-token coding-agent SKILL.md.",
            synopsis: "parts skill --install [--target repo|claude|codex|opencode|cursor|all] | --print | --tokens [--json]",
            flags: vec![
                SchemaFlag {
                    flag: "--install",
                    description: "Write skill files to harness directories",
                },
                SchemaFlag {
                    flag: "--tokens",
                    description: "Report conservative BPE token estimate",
                },
            ],
            exit_codes: exit_map_standard(),
            json_fields: vec!["target", "tokens_estimate", "within_budget", "installed"],
            examples: vec![
                "parts skill --tokens --json",
                "parts skill --install --target repo",
            ],
        },
        SchemaCommand {
            name: "mcp",
            group: "Agent & Studio",
            summary: "Run the 53-tool stdio JSON-RPC 2.0 MCP server (`2024-11-05`) for coding agents.",
            synopsis: "parts mcp",
            flags: vec![],
            exit_codes: exit_map_standard(),
            json_fields: vec!["jsonrpc", "id", "result"],
            examples: vec!["parts mcp"],
        },
    ];
    for command in &mut commands {
        if matches!(command.name, "render" | "snap") {
            command.flags.extend([
                SchemaFlag {
                    flag: "--metrology-sim",
                    description: "Synthetic scan deviation",
                },
                SchemaFlag {
                    flag: "--mold-fill",
                    description: "Mold flow arrival time",
                },
                SchemaFlag {
                    flag: "--em-field",
                    description: "Electric field",
                },
                SchemaFlag {
                    flag: "--mpm-damage",
                    description: "Impact damage",
                },
                SchemaFlag {
                    flag: "--multiphase",
                    description: "Seal and cooling margin",
                },
                SchemaFlag {
                    flag: "--battery-thermal",
                    description: "Cell heat and swelling",
                },
                SchemaFlag {
                    flag: "--mach",
                    description: "Mach number",
                },
                SchemaFlag {
                    flag: "--durability",
                    description: "Durability risk",
                },
                SchemaFlag {
                    flag: "--optics-rf",
                    description: "Optical and RF ray paths",
                },
            ]);
        }
    }
    for (group, spec) in V4_COMMANDS
        .iter()
        .map(|spec| ("Tooling, Lab & Factory", spec))
        .chain(
            FRONTIER_COMMANDS
                .iter()
                .map(|spec| ("Frontier physics", spec)),
        )
        .chain(
            LIFECYCLE_COMMANDS
                .iter()
                .map(|spec| ("Product lifecycle", spec)),
        )
        .chain(
            CONTINUUM_COMMANDS
                .iter()
                .map(|spec| ("Continuum physics", spec)),
        )
    {
        let mut flags: Vec<_> = spec
            .flags
            .iter()
            .map(|&(flag, description)| SchemaFlag { flag, description })
            .collect();
        flags.push(SchemaFlag {
            flag: "--json",
            description: "Machine-readable results",
        });
        commands.push(SchemaCommand {
            name: spec.name,
            group,
            summary: spec.summary,
            synopsis: spec.usage,
            flags,
            exit_codes: exit_map_check(),
            json_fields: spec.fields.to_vec(),
            examples: vec![spec.example],
        });
    }
    commands
}

pub(crate) struct V4Command {
    pub name: &'static str,
    pub summary: &'static str,
    pub usage: &'static str,
    pub flags: &'static [(&'static str, &'static str)],
    fields: &'static [&'static str],
    example: &'static str,
}
pub(crate) fn v4_command(name: &str) -> Option<&'static V4Command> {
    V4_COMMANDS
        .iter()
        .chain(FRONTIER_COMMANDS)
        .chain(LIFECYCLE_COMMANDS)
        .chain(CONTINUUM_COMMANDS)
        .find(|c| c.name == name)
}

pub(super) fn is_lifecycle(verb: &str) -> bool {
    LIFECYCLE_COMMANDS.iter().any(|c| c.name == verb)
}

pub(crate) fn is_continuum(verb: &str) -> bool {
    CONTINUUM_COMMANDS.iter().any(|c| c.name == verb)
}

const CONTINUUM_COMMANDS: &[V4Command] = &[
    V4Command {
        name: "buckle",
        summary: "Member buckling and rotor separation (alias rotor)",
        usage: "parts buckle <target> [--bc pinned_pinned|fixed_free|fixed_pinned|fixed_fixed] [--load-n N] [--rpm rpm] [--balance G1.0|G2.5|G6.3] [--json]",
        flags: &[
            ("--bc", "pinned_pinned|fixed_free|fixed_pinned|fixed_fixed"),
            ("--load-n", "N"),
            ("--rpm", "rpm"),
            ("--balance", "G1.0|G2.5|G6.3"),
        ],
        fields: &[
            "buckle_sf",
            "whirl_margin_pct",
            "members",
            "rotor",
            "spec",
            "metrics",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts buckle samples/frontiers/vtol-fan-pod.parts --rpm 4200 --json",
    },
    V4Command {
        name: "dem",
        summary: "Wheel sinkage, traction or hopper flow",
        usage: "parts dem <target> [--soil lunar_regolith|dry_sand|loose_clay|wet_loam] [--gravity m/s²] [--load-n N] [--slip ratio] [--json]",
        flags: &[
            ("--soil", "lunar_regolith|dry_sand|loose_clay|wet_loam"),
            ("--gravity", "m/s²"),
            ("--load-n", "N"),
            ("--slip", "ratio"),
        ],
        fields: &[
            "wheel",
            "hopper",
            "part_name",
            "spec",
            "metrics",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts dem samples/frontiers/lunar-wheel.parts --json",
    },
    V4Command {
        name: "tribology",
        summary: "Contact film, gear stress, wear and bearing life",
        usage: "parts tribology <target> [--lubricant iso_vg32|iso_vg68|iso_vg220|pao46|dry] [--load-n N] [--rpm rpm] [--hours h] [--json]",
        flags: &[
            ("--lubricant", "iso_vg32|iso_vg68|iso_vg220|pao46|dry"),
            ("--load-n", "N"),
            ("--rpm", "rpm"),
            ("--hours", "h"),
        ],
        fields: &[
            "gear",
            "bearing",
            "gear_contact",
            "bearing_contact",
            "spec",
            "metrics",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts tribology bearing-block --rpm 1500 --json",
    },
    V4Command {
        name: "vibe",
        summary: "Random vibration fatigue and shock response",
        usage: "parts vibe <target> [--profile nasa_gevs|falcon9|mil810h_truck] [--q factor] [--duration-s s] [--srs-g g] [--json]",
        flags: &[
            ("--profile", "nasa_gevs|falcon9|mil810h_truck"),
            ("--q", "factor"),
            ("--duration-s", "s"),
            ("--srs-g", "g"),
        ],
        fields: &[
            "psd",
            "srs",
            "sound",
            "spec",
            "metrics",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts vibe samples/frontiers/cubesat-3u.parts --json",
    },
    V4Command {
        name: "rad",
        summary: "Orbital radiation and eclipse temperature extremes",
        usage: "parts rad <target> [--orbit leo_400|geo|lunar_surface|deep_space] [--beta-deg degrees] [--coating black_anodize|white_paint|gold_mli|bare_aluminum|solar_cell] [--mli-layers count] [--internal-w W] [--json]",
        flags: &[
            ("--orbit", "leo_400|geo|lunar_surface|deep_space"),
            ("--beta-deg", "degrees"),
            (
                "--coating",
                "black_anodize|white_paint|gold_mli|bare_aluminum|solar_cell",
            ),
            ("--mli-layers", "count"),
            ("--internal-w", "W"),
        ],
        fields: &[
            "t_min_c",
            "t_max_c",
            "hot",
            "cold",
            "spec",
            "metrics",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts rad samples/frontiers/cubesat-3u.parts --beta-deg 30 --json",
    },
    V4Command {
        name: "mag",
        summary: "Nonlinear magnetic field and eddy heating",
        usage: "parts mag <target> [--core m19|steel_1018|permendur|ferrite|air] [--ampere-turns At] [--air-gap-mm mm] [--rpm rpm] [--freq-hz Hz] [--json]",
        flags: &[
            ("--core", "m19|steel_1018|permendur|ferrite|air"),
            ("--ampere-turns", "At"),
            ("--air-gap-mm", "mm"),
            ("--rpm", "rpm"),
            ("--freq-hz", "Hz"),
        ],
        fields: &[
            "peak_b_t",
            "eddy_power_w",
            "hoop_stress_pa",
            "spec",
            "metrics",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts mag samples/frontiers/tokamak-sector.parts --json",
    },
    V4Command {
        name: "wave-optics",
        summary: "Pupil diffraction, thin films and thermal lensing",
        usage: "parts wave-optics <target> [--wavelength-nm nm] [--aperture-mm mm] [--focal-mm mm] [--coating bare|ar_mgf2|bragg_9pair] [--laser-w W] [--substrate fused_silica|bk7|znse|sapphire] [--json]",
        flags: &[
            ("--wavelength-nm", "nm"),
            ("--aperture-mm", "mm"),
            ("--focal-mm", "mm"),
            ("--coating", "bare|ar_mgf2|bragg_9pair"),
            ("--laser-w", "W"),
            ("--substrate", "fused_silica|bk7|znse|sapphire"),
        ],
        fields: &[
            "diffraction",
            "coating",
            "thermal",
            "spec",
            "metrics",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts wave-optics samples/frontiers/abyss-pod.parts --wavelength-nm 532 --json",
    },
    V4Command {
        name: "plasma",
        summary: "Ion grid lifetime, toroidal confinement or rarefied flow",
        usage: "parts plasma <target> [--mode ion_thruster|tokamak|dsmc] [--propellant xe|kr|ar|n2] [--accel-v V] [--grid molybdenum|carbon] [--altitude-km km] [--json]",
        flags: &[
            ("--mode", "ion_thruster|tokamak|dsmc"),
            ("--propellant", "xe|kr|ar|n2"),
            ("--accel-v", "Accelerator grid bias magnitude in V"),
            ("--grid", "molybdenum|carbon"),
            (
                "--altitude-km",
                "DSMC screening altitude in km, at least 90",
            ),
        ],
        fields: &[
            "thruster",
            "tokamak",
            "flow",
            "spec",
            "metrics",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts plasma samples/frontiers/ion-thruster.parts --accel-v 200 --json",
    },
    V4Command {
        name: "frontiers-verify",
        summary: "Compile and screen all ten Frontier assemblies",
        usage: "parts frontiers-verify [--dir path] [--json]",
        flags: &[("--dir", "path")],
        fields: &[
            "assemblies",
            "assembly_count",
            "dir",
            "engine_runs",
            "part_count",
            "watertight_count",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts frontiers-verify --dir samples/frontiers --json",
    },
];

const LIFECYCLE_COMMANDS: &[V4Command] = &[
    V4Command {
        name: "comply",
        summary: "Screen accessible surfaces and material declarations",
        usage: "parts comply <target> [--standard iec62368|en71|ce|ul94] [--temp-c C] [--json]",
        flags: &[("--standard", "iec62368|en71|ce|ul94"), ("--temp-c", "C")],
        fields: &[
            "standard",
            "checks",
            "touches",
            "probes",
            "small_parts",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts comply field-synth --temp-c 45 --json",
    },
    V4Command {
        name: "feel",
        summary: "Predict force, travel and modal sound",
        usage: "parts feel <target> [--mechanism snap_dome|cantilever|detent] [--material aluminum|steel|abs|pc|petg|tpu] [--wav out.wav] [--json]",
        flags: &[
            ("--mechanism", "snap_dome|cantilever|detent"),
            ("--material", "aluminum|steel|abs|pc|petg|tpu"),
            ("--wav", "out.wav"),
        ],
        fields: &[
            "tactile",
            "sound",
            "curve",
            "wav",
            "wav_bytes",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts feel field-synth --wav click.wav --json",
    },
    V4Command {
        name: "ergo",
        summary: "Audit hand fit, wrist torque and tool clearance",
        usage: "parts ergo <target> [--percentile p5_female|p50_mixed|p95_male] [--tool hex_key|screwdriver|solder_iron] [--json]",
        flags: &[
            ("--percentile", "p5_female|p50_mixed|p95_male"),
            ("--tool", "hex_key|screwdriver|solder_iron"),
        ],
        fields: &[
            "grip",
            "fasteners",
            "solder_sites",
            "checks",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts ergo field-synth --tool hex_key --json",
    },
    V4Command {
        name: "env",
        summary: "Screen galvanic couples, chemical attack and UV exposure",
        usage: "parts env <target> [--environment indoor|outdoor|marine|industrial] [--exposure acetone|ipa|fuel|salt_spray|oil|none] [--uv-hours hours] [--json]",
        flags: &[
            ("--environment", "indoor|outdoor|marine|industrial"),
            ("--exposure", "acetone|ipa|fuel|salt_spray|oil|none"),
            ("--uv-hours", "hours"),
        ],
        fields: &[
            "pairs",
            "polymers",
            "checks",
            "uv_hours",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts env field-synth --environment marine --json",
    },
    V4Command {
        name: "pack",
        summary: "Size a carton and foam cradle and check transit shocks",
        usage: "parts pack <target> [--box fefco_0201|fefco_0427] [--flute B|E] [--drop-mm mm] [--foam eva_30|eva_45|pu_25] [--pallet euro|us_gma] [--dxf box.dxf] [--foam-dxf foam.dxf] [--cradle-step cradle.step] [--json]",
        flags: &[
            ("--box", "fefco_0201|fefco_0427"),
            ("--flute", "B|E"),
            ("--drop-mm", "mm"),
            ("--foam", "eva_30|eva_45|pu_25"),
            ("--pallet", "euro|us_gma"),
            ("--dxf", "box.dxf"),
            ("--foam-dxf", "foam.dxf"),
            ("--cradle-step", "cradle.step"),
        ],
        fields: &[
            "box_outer_mm",
            "gross_kg",
            "drops",
            "pallets",
            "dxf",
            "foam_dxf",
            "cradle_step",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts pack field-synth --dxf box.dxf --json",
    },
    V4Command {
        name: "metal-fab",
        summary: "Screen casting, weld distortion or powder bed fusion",
        usage: "parts metal-fab <target> [--process casting|welding|lpbf] [--alloy name] [--json]",
        flags: &[("--process", "casting|welding|lpbf"), ("--alloy", "name")],
        fields: &[
            "casting",
            "welding",
            "lpbf",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts metal-fab field-synth --process casting --alloy A356 --json",
    },
    V4Command {
        name: "linkage",
        summary: "Synthesize a planar linkage or flexure from a design or preset",
        usage: "parts linkage <target_or_preset> [--kind four_bar|six_bar|flexure_stage|flexure_notch|flexure_cross] [--emit out.parts] [--json]",
        flags: &[
            (
                "--kind",
                "four_bar|six_bar|flexure_stage|flexure_notch|flexure_cross",
            ),
            ("--emit", "out.parts"),
        ],
        fields: &[
            "kind",
            "transmission_deg",
            "stiffness",
            "emit",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts linkage four_bar --emit bar.parts --json",
    },
    V4Command {
        name: "repair",
        summary: "Plan teardown and estimate repairability",
        usage: "parts repair <target> [--target-part name] [--json]",
        flags: &[("--target-part", "name")],
        fields: &[
            "targets",
            "steps",
            "score",
            "total_seconds",
            "tools",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts repair field-synth --target-part battery_door --json",
    },
    V4Command {
        name: "lca",
        summary: "Estimate cradle-to-gate CO2e and freight",
        usage: "parts lca <target> [--grid eu|us|global|renewable] [--recycled-pct percent] [--freight ocean|rail|truck|air] [--distance-km km] [--json]",
        flags: &[
            ("--grid", "eu|us|global|renewable"),
            ("--recycled-pct", "percent"),
            ("--freight", "ocean|rail|truck|air"),
            ("--distance-km", "km"),
        ],
        fields: &[
            "rows",
            "total_kg_co2e",
            "transport_kg_co2e",
            "hotspot",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts lca field-synth --grid eu --json",
    },
    V4Command {
        name: "meta",
        summary: "Generate an auxetic, phononic or thermal unit cell array",
        usage: "parts meta <kind> [--poisson ratio] [--stopband-hz Hz] [--stl out.stl] [--json]",
        flags: &[
            ("--poisson", "ratio"),
            ("--stopband-hz", "Hz"),
            ("--stl", "out.stl"),
        ],
        fields: &[
            "kind",
            "nu_xy",
            "band_gap_hz",
            "anisotropy_ratio",
            "watertight",
            "stl",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts meta auxetic --poisson -0.5 --stl pad.stl --json",
    },
    V4Command {
        name: "clone",
        summary: "Reconstruct a gear or bracket from a scan or demo-broken-gear / demo-broken-bracket",
        usage: "parts clone <scan.ply|scan.xyz|preset> [--kind auto|gear|bracket] [--reinforce] [--emit out.parts] [--json]",
        flags: &[
            ("--kind", "auto|gear|bracket"),
            ("--reinforce", "Reinforce recovered part"),
            ("--emit", "out.parts"),
        ],
        fields: &[
            "kind",
            "gear",
            "bracket",
            "watertight",
            "emit",
            "parts_source",
            "diagnostics",
            "passed",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts clone demo-broken-gear --reinforce --emit gear.parts --json",
    },
];

const FRONTIER_COMMANDS: &[V4Command] = &[
    V4Command {
        name: "em",
        summary: "Enclosure EMI and optional reference Qi coils",
        usage: "parts em <file> [--freq-ghz F] [--seam-mm G] [--qi] [--json]",
        flags: &[
            ("--freq-ghz", "Frequency in GHz"),
            ("--seam-mm", "PEC seam width in mm"),
            ("--qi", "Evaluate inductive coupling"),
        ],
        fields: &[
            "sweep",
            "radiation",
            "qi",
            "diagnostics",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts em quad-drone-pod --qi --json",
    },
    V4Command {
        name: "mpm",
        summary: "Impact damage and optional tank slosh",
        usage: "parts mpm <file> [--drop-m H] [--slosh] [--json]",
        flags: &[
            ("--drop-m", "Drop height in metres"),
            ("--slosh", "Run the reference SPH tank"),
        ],
        fields: &[
            "peak_damage",
            "fractured_fraction",
            "slosh",
            "diagnostics",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts mpm quad-drone-pod --drop-m 1 --json",
    },
    V4Command {
        name: "multiphase",
        summary: "Immersion seal and cold plate cooling",
        usage: "parts multiphase <file> [--ip67|--ip68] [--depth-m D] [--heat-w W] [--json]",
        flags: &[
            ("--ip67", "One metre immersion"),
            ("--ip68", "Custom immersion"),
            ("--depth-m", "Depth in metres"),
            ("--heat-w", "Heat load in watts"),
        ],
        fields: &["seal", "plate", "diagnostics", "ok", "exit_code", "file"],
        example: "parts multiphase ev-battery-module --ip68 --depth-m 2 --json",
    },
    V4Command {
        name: "battery",
        summary: "Cell discharge, runaway containment and swelling",
        usage: "parts battery <file> [--chemistry nmc811|lfp|nca|lipo] [--barrier-mm B] [--cycles N] [--json]",
        flags: &[
            ("--chemistry", "nmc811|lfp|nca|lipo"),
            ("--barrier-mm", "Barrier thickness in mm"),
            ("--cycles", "Service cycles"),
        ],
        fields: &[
            "discharge",
            "propagation",
            "swelling",
            "minimum_firewall_mm",
            "diagnostics",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts battery ev-battery-module --cycles 1000 --json",
    },
    V4Command {
        name: "iga",
        summary: "Local NURBS stress concentration",
        usage: "parts iga <file> [--load-n F] [--json]",
        flags: &[("--load-n", "Load in newtons on the gross YZ section")],
        fields: &[
            "face_path",
            "kt_factor",
            "peak_von_mises_mpa",
            "diagnostics",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts iga bearing-block --load-n 100 --json",
    },
    V4Command {
        name: "compressible",
        summary: "Nozzle or prescribed inlet Mach flow",
        usage: "parts compressible <file> [--mach M] [--area-ratio R] [--chamber-bar P] [--json]",
        flags: &[
            ("--mach", "Prescribe planar inlet Mach"),
            ("--area-ratio", "Exit to throat area ratio"),
            ("--chamber-bar", "Stagnation pressure in bar"),
        ],
        fields: &[
            "peak_mach",
            "exit_mach",
            "thrust_n",
            "mass_flow_kg_s",
            "diagnostics",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts compressible aerospike-thruster --chamber-bar 10 --json",
    },
    V4Command {
        name: "durability",
        summary: "Fatigue duty, laminate reserve and ten-year moisture",
        usage: "parts durability <file> [--years Y] [--rh-pct R] [--cycles N] [--json]",
        flags: &[
            ("--years", "Fatigue duty years"),
            ("--rh-pct", "Relative humidity percent"),
            ("--cycles", "Total duty cycles"),
        ],
        fields: &[
            "fatigue",
            "laminate",
            "moisture",
            "diagnostics",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts durability bearing-block --years 10 --json",
    },
    V4Command {
        name: "train-surrogate",
        summary: "Train and checksum a local physics surrogate",
        usage: "parts train-surrogate <file> [--samples N] [--out <path>] [--json]",
        flags: &[
            ("--samples", "Number of training designs"),
            ("--out", "Output sidecar path"),
        ],
        fields: &[
            "out",
            "samples",
            "validation_l2",
            "median_latency_us",
            "diagnostics",
            "ok",
            "exit_code",
            "file",
        ],
        example: "parts train-surrogate bearing-block --samples 24 --json",
    },
];

const V4_COMMANDS: &[V4Command] = &[
    V4Command {
        name: "mold",
        summary: "Compile core, cavity, draft, cooling and fill",
        usage: "parts mold <file> [--polymer <abs|pc|pa66|pp|pom|tpu>] [--steel <p20|h13|7075>] [--min-draft <degrees>] [--out-dir <directory>] [--json]",
        flags: &[
            ("--polymer", "abs|pc|pa66|pp|pom|tpu"),
            ("--steel", "p20|h13|7075"),
            ("--min-draft", "degrees"),
            ("--out-dir", "directory"),
        ],
        fields: &["audit", "cooling", "fill", "passed"],
        example: "parts mold cable-clip --out-dir tool --json",
    },
    V4Command {
        name: "cam5x",
        summary: "Plan RTCP machining and check holder clearance",
        usage: "parts cam5x <file> [--mode <swarf|flowline>] [--machine <ac|bc>] [--out <path.nc>] [--json]",
        flags: &[
            ("--mode", "swarf|flowline"),
            ("--machine", "ac|bc"),
            ("--out", "path.nc"),
        ],
        fields: &["strategy", "layout", "collisions", "gcode"],
        example: "parts cam5x servo-bracket --mode flowline --json",
    },
    V4Command {
        name: "lathe",
        summary: "Plan CNC turning cycles",
        usage: "parts lathe <file> [--thread <M10x1.5>] [--post <fanuc|haas|linuxcnc>] [--out <path.nc>] [--json]",
        flags: &[
            ("--thread", "M10x1.5"),
            ("--post", "fanuc|haas|linuxcnc"),
            ("--out", "path.nc"),
        ],
        fields: &["features", "cycle_time_s", "gcode"],
        example: "parts lathe shaft.parts --thread M10x1.5 --json",
    },
    V4Command {
        name: "scan-diff",
        summary: "Inspect a point cloud against CAD",
        usage: "parts scan-diff <file> <scan.ply|stl|xyz|--synthetic> [--tol <mm>] [--cal-out <lock.toml>] [--json]",
        flags: &[
            ("--synthetic", "demo"),
            ("--tol", "mm"),
            ("--cal-out", "lock.toml"),
        ],
        fields: &["rms_mm", "gdt", "diagnostics", "passed"],
        example: "parts scan-diff bearing-block --synthetic --json",
    },
    V4Command {
        name: "lab",
        summary: "Reconcile named dimensions or the first length parameter with caliper readings",
        usage: "parts lab <file> --caliper <csv|text> [--tol <mm>] [--json]",
        flags: &[("--caliper", "csv|text"), ("--tol", "mm")],
        fields: &["readings", "diagnostics", "passed"],
        example: "parts lab bearing-block --caliper \"pitch 54 mm\" --json",
    },
    V4Command {
        name: "test",
        summary: "Run a hardware test matrix",
        usage: "parts test <suite.parttest> [--junit <path.xml>] [--json]",
        flags: &[("--junit", "path.xml")],
        fields: &["total_cases", "passed", "failed", "cases"],
        example: "parts test assembly.parttest --junit tests.xml --json",
    },
    V4Command {
        name: "circuit",
        summary: "Compute pack sag, ampacity, heat and runtime",
        usage: "parts circuit <file> [--battery <3S|4S|6S|12S>] [--capacity-mah <mAh>] [--current-a <amps>] [--json]",
        flags: &[
            ("--battery", "3S|4S|6S|12S"),
            ("--capacity-mah", "mAh"),
            ("--current-a", "amps"),
        ],
        fields: &[
            "bus_v",
            "sag_v",
            "peak",
            "nominal_minutes",
            "ampacity",
            "diagnostics",
        ],
        example: "parts circuit rover-actuator --current-a 12 --json",
    },
    V4Command {
        name: "sim",
        summary: "Simulate ABA joint control and estimate stability and flex fatigue",
        usage: "parts sim <file> [--duration <seconds>] [--export-mjcf <path.xml>] [--export-usd <path.usda>] [--export-sdf <path.sdf>] [--json]",
        flags: &[
            ("--duration", "seconds"),
            ("--export-mjcf", "path.xml"),
            ("--export-usd", "path.usda"),
            ("--export-sdf", "path.sdf"),
        ],
        fields: &["stable", "final_state", "fatigue", "min_tip_margin_m"],
        example: "parts sim geared-latch --duration 2 --json",
    },
    V4Command {
        name: "aero",
        summary: "Estimate rotor performance, flutter and sound pressure",
        usage: "parts aero <file> [--rpm <rev/min>] [--cruise-ms <m/s>] [--json]",
        flags: &[("--rpm", "rev/min"), ("--cruise-ms", "m/s")],
        fields: &["cl", "cd", "thrust_n", "flutter_margin", "peak_spl_dba_1m"],
        example: "parts aero actuator-pod --rpm 8000 --json",
    },
    V4Command {
        name: "optics",
        summary: "Trace sensor and light-pipe rays",
        usage: "parts optics <file> [--fov <degrees>] [--json]",
        flags: &[("--fov", "degrees")],
        fields: &[
            "occluded_percent",
            "transmission_percent",
            "tir_count",
            "diagnostic",
        ],
        example: "parts optics actuator-pod --fov 90 --json",
    },
    V4Command {
        name: "rf",
        summary: "Screen antenna clearance",
        usage: "parts rf <file> [--freq-ghz <GHz>] [--json]",
        flags: &[("--freq-ghz", "GHz")],
        fields: &["sky_view_percent", "offending_faces", "diagnostic"],
        example: "parts rf quad-drone-pod --freq-ghz 2.4 --json",
    },
    V4Command {
        name: "factory",
        summary: "Estimate batch costs and generate assembly instructions",
        usage: "parts factory <file> [--qty <comma-separated-counts>] [--config <factory.toml>] [--manual <path.html>] [--manifest <path.toml>] [--json]",
        flags: &[
            ("--qty", "comma-separated-counts"),
            ("--config", "factory.toml"),
            ("--manual", "path.html"),
            ("--manifest", "path.toml"),
        ],
        fields: &["batch_curve", "break_even_crossings", "top_levers"],
        example: "parts factory bearing-block --qty 1,10,100 --json",
    },
    V4Command {
        name: "pr-pack",
        summary: "Write an interactive spatial PR review",
        usage: "parts pr-pack <file> [--base <base.parts|HEAD>] [-o <path.html>] [--json]",
        flags: &[("--base", "base.parts|HEAD"), ("--out", "path.html")],
        fields: &["out", "html_bytes", "iou_percent", "regressions", "fixes"],
        example: "parts pr-pack bearing-block --base HEAD -o review.html --json",
    },
];

pub(super) fn diagnostic_meaning(code: &str) -> Option<&'static str> {
    all_schema_diagnostics()
        .into_iter()
        .find(|d| d.code == code)
        .map(|d| d.meaning)
}

fn all_schema_diagnostics() -> Vec<SchemaDiagnostic> {
    vec![
        SchemaDiagnostic {
            code: "#EMI_LEAK!",
            category: "em",
            meaning: "Radiated emissions above limit",
            recovery: "Improve shielding or close seams",
        },
        SchemaDiagnostic {
            code: "#VSWR!",
            category: "em",
            meaning: "Antenna mismatch",
            recovery: "Tune the feed impedance",
        },
        SchemaDiagnostic {
            code: "#SHATTER!",
            category: "mpm",
            meaning: "Impact fracture",
            recovery: "Reinforce the impact zone",
        },
        SchemaDiagnostic {
            code: "#IP_LEAK!",
            category: "multiphase",
            meaning: "Immersion seal breach",
            recovery: "Check gasket squeeze and bolt pitch",
        },
        SchemaDiagnostic {
            code: "#RUNAWAY!",
            category: "battery",
            meaning: "Runaway propagation",
            recovery: "Increase cell isolation or cooling",
        },
        SchemaDiagnostic {
            code: "#SWELL!",
            category: "battery",
            meaning: "Excessive cell swelling pressure",
            recovery: "Increase housing clearance",
        },
        SchemaDiagnostic {
            code: "#CHOKED!",
            category: "compressible",
            meaning: "Sonic flow restriction",
            recovery: "Check throat area and mass flow",
        },
        SchemaDiagnostic {
            code: "#SHOCK!",
            category: "compressible",
            meaning: "Shock pressure rise",
            recovery: "Check expansion ratio and back pressure",
        },
        SchemaDiagnostic {
            code: "#FATIGUE_LIFE!",
            category: "durability",
            meaning: "Insufficient fatigue life",
            recovery: "Reduce stress range or flaw size",
        },
        SchemaDiagnostic {
            code: "#DELAM!",
            category: "durability",
            meaning: "Laminate failure",
            recovery: "Review ply orientation and loading",
        },
        SchemaDiagnostic {
            code: "#MOISTURE!",
            category: "durability",
            meaning: "Moisture conditioning limit",
            recovery: "Check material and wet fit",
        },
        SchemaDiagnostic {
            code: "#FINGER_PROBE!",
            category: "comply",
            meaning: "Articulated probe reaches a hazard",
            recovery: "Check the witness point and add a baffle or narrow the opening. Run parts comply <target> --json.",
        },
        SchemaDiagnostic {
            code: "#PINCH!",
            category: "comply",
            meaning: "Gap closes through the danger band",
            recovery: "Inspect the sweep and guard the moving interface. Run parts comply <target> --json.",
        },
        SchemaDiagnostic {
            code: "#CHOKE!",
            category: "comply",
            meaning: "Detachable part fits the fixture",
            recovery: "Review retention and accessibility after abuse. Run parts comply <target> --json.",
        },
        SchemaDiagnostic {
            code: "#BURN_RISK!",
            category: "comply",
            meaning: "Reachable surface exceeds its touch limit",
            recovery: "Verify contact time, material and surface temperature. Run parts comply <target> --json.",
        },
        SchemaDiagnostic {
            code: "#COMPLIANCE!",
            category: "comply",
            meaning: "Required declaration fails or lacks evidence",
            recovery: "Review grade, concentration and process records. Run parts comply <target> --json.",
        },
        SchemaDiagnostic {
            code: "#FEEL!",
            category: "feel",
            meaning: "Invalid mechanism, sound input or missed tactile target",
            recovery: "Check peak, travel, snap ratio, class and material. Run parts feel <target> --json.",
        },
        SchemaDiagnostic {
            code: "#WRENCH_SWING!",
            category: "ergo",
            meaning: "Continuous hex-key stroke is too short",
            recovery: "Inspect the obstacle at the end of the widest arc. Run parts ergo <target> --json.",
        },
        SchemaDiagnostic {
            code: "#TOOL_ACCESS!",
            category: "ergo",
            meaning: "Insertion, solder approach or hand envelope fails",
            recovery: "Review shaft, handle, tip and thumb clearances. Run parts ergo <target> --json.",
        },
        SchemaDiagnostic {
            code: "#ERGO_TORQUE!",
            category: "ergo",
            meaning: "Wrist moment exceeds duty limit",
            recovery: "Move the grip or redistribute mass. Run parts ergo <target> --json.",
        },
        SchemaDiagnostic {
            code: "#GALVANIC!",
            category: "env",
            meaning: "Potential or area-weighted risk requires review",
            recovery: "Check conductor pair, environment and isolation. Run parts env <target> --json.",
        },
        SchemaDiagnostic {
            code: "#CHEM!",
            category: "env",
            meaning: "Polymer and chemical exposure need review",
            recovery: "Check grade, stress, concentration and barrier. Run parts env <target> --json.",
        },
        SchemaDiagnostic {
            code: "#UV_DEGRADE!",
            category: "env",
            meaning: "Outdoor exposure threatens the polymer",
            recovery: "Verify stabilized stock or protective finish. Run parts env <target> --json.",
        },
        SchemaDiagnostic {
            code: "#PACK_SHOCK!",
            category: "pack",
            meaning: "Cushion densifies or exceeds fragility limit",
            recovery: "Recheck dynamic curve, supported area and thickness. Run parts pack <target> --json.",
        },
        SchemaDiagnostic {
            code: "#HOTSPOT!",
            category: "metal-fab",
            meaning: "Late-freezing section needs feeding",
            recovery: "Inspect local modulus and riser placement. Run parts metal-fab <target> --json.",
        },
        SchemaDiagnostic {
            code: "#WELD_WARP!",
            category: "metal-fab",
            meaning: "Predicted distortion exceeds tolerance",
            recovery: "Compare balanced and backstep runs at equal heat. Run parts metal-fab <target> --json.",
        },
        SchemaDiagnostic {
            code: "#RECOATER!",
            category: "metal-fab",
            meaning: "Raised edge faces the blade",
            recovery: "Review yaw, layer height and anchor spacing. Run parts metal-fab <target> --json.",
        },
        SchemaDiagnostic {
            code: "#POWDER_TRAP!",
            category: "metal-fab",
            meaning: "No adequate powder escape path",
            recovery: "Open a drain and refine the voxel grid. Run parts metal-fab <target> --json.",
        },
        SchemaDiagnostic {
            code: "#BINDING!",
            category: "linkage",
            meaning: "Incomplete rotation or transmission margin below 40°",
            recovery: "Check branch, toggle and pivot spacing. Run parts linkage <target> --json.",
        },
        SchemaDiagnostic {
            code: "#REPAIR_SCORE!",
            category: "repair",
            meaning: "Repair score misses the selected minimum",
            recovery: "Inspect depth, tool changes and destructive operations. Run parts repair <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::Buckle.as_str(),
            category: "buckle",
            meaning: "Compression reaches member capacity",
            recovery: "Check unsupported span and restraint. Run parts buckle <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::Whirl.as_str(),
            category: "buckle",
            meaning: "Rotor critical speed separation is inadequate",
            recovery: "Check balance and operating RPM. Run parts buckle <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::Sinkage.as_str(),
            category: "dem",
            meaning: "Wheel penetration exceeds the soil limit",
            recovery: "Check slip, contact width and wheel load. Run parts dem <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::Arching.as_str(),
            category: "dem",
            meaning: "Granular flow may bridge at the outlet",
            recovery: "Check orifice size and particle diameter. Run parts dem <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::Scuff.as_str(),
            category: "tribology",
            meaning: "Contact temperature exceeds oil limit",
            recovery: "Review sliding speed and lubricant. Run parts tribology <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::Pitting.as_str(),
            category: "tribology",
            meaning: "Gear contact stress exceeds capacity",
            recovery: "Check face width and tangential load. Run parts tribology <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::WearLife.as_str(),
            category: "tribology",
            meaning: "Contact wear or bearing life misses duty",
            recovery: "Review roughness and duty hours. Run parts tribology <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::VibePsd.as_str(),
            category: "vibe",
            meaning: "Vibration stress or accumulated damage exceeds limits",
            recovery: "Check qualification spectrum and damping. Run parts vibe <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::SrsExceed.as_str(),
            category: "vibe",
            meaning: "Shock response exceeds its limit curve",
            recovery: "Review pulse and isolation. Run parts vibe <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::RadHot.as_str(),
            category: "rad",
            meaning: "Orbital temperature exceeds upper limit",
            recovery: "Check dissipation and emissivity. Run parts rad <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::RadCold.as_str(),
            category: "rad",
            meaning: "Orbital temperature is below lower limit",
            recovery: "Check eclipse exposure and insulation. Run parts rad <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::Saturation.as_str(),
            category: "mag",
            meaning: "Peak field exceeds magnetic limit",
            recovery: "Review excitation and core area. Run parts mag <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::EddyHeat.as_str(),
            category: "mag",
            meaning: "Eddy current heating exceeds thermal margin",
            recovery: "Review ripple and lamination thickness. Run parts mag <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::Diffraction.as_str(),
            category: "wave-optics",
            meaning: "Diffraction quality misses target",
            recovery: "Inspect pupil and wavefront error. Run parts wave-optics <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::ThermalLens.as_str(),
            category: "wave-optics",
            meaning: "Laser heating shifts focus beyond tolerance",
            recovery: "Check absorption and beam waist. Run parts wave-optics <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::SputterLife.as_str(),
            category: "plasma",
            meaning: "Predicted grid life is shorter than mission",
            recovery: "Check accelerator voltage and grid material. Run parts plasma <target> --json.",
        },
        SchemaDiagnostic {
            code: parts_proof::DiagnosticCode::KnudsenHeat.as_str(),
            category: "plasma",
            meaning: "Rarefied gas heat flux exceeds wall limit",
            recovery: "Review atmospheric density and shielding. Run parts plasma <target> --json.",
        },
        SchemaDiagnostic {
            code: "#SURROGATE_OOD!",
            category: "train-surrogate",
            meaning: "Prediction outside training domain",
            recovery: "Verify with the exact solver",
        },
        SchemaDiagnostic {
            code: "#FOV_CLIP!",
            category: "optics",
            meaning: "Sensor field of view obstructed",
            recovery: "Move the sensor or open the aperture",
        },
        SchemaDiagnostic {
            code: "#RF_BLOCKED!",
            category: "rf",
            meaning: "Antenna clearance obstructed",
            recovery: "Move the feed away from shielding",
        },
        SchemaDiagnostic {
            code: "#AMPACITY!",
            category: "circuit",
            meaning: "Current exceeds conductor rating",
            recovery: "Increase conductor area or reduce current",
        },
        SchemaDiagnostic {
            code: "#METROLOGY!",
            category: "lab",
            meaning: "Measured geometry outside tolerance or insufficient evidence",
            recovery: "Check alignment, datum and units",
        },
        SchemaDiagnostic {
            code: "#DRAFT!",
            category: "mold",
            meaning: "Insufficient draft or trapped undercut",
            recovery: "Increase taper or change pull direction",
        },
        SchemaDiagnostic {
            code: "#UNIT!",
            category: "syntax",
            meaning: "Missing or incompatible physical unit on a dimension, angle, load, or parameter.",
            recovery: "Add or match the declared unit (e.g. `mm`, `deg`, `N`, `MPa`, `C`, `Hz`) and re-run `parts check <file> --json`.",
        },
        SchemaDiagnostic {
            code: "#REF!",
            category: "syntax",
            meaning: "Referenced semantic face path, part, SKU, or parameter name does not exist.",
            recovery: "Run `parts inspect <file> --json` or `parts review <file> --json` to list exact valid face & parameter names.",
        },
        SchemaDiagnostic {
            code: "#SOLID!",
            category: "geometry",
            meaning: "Solid is non-watertight, open-shell, self-intersecting, or degenerate zero-volume.",
            recovery: "Run `parts inspect <file> --json` and verify Boolean overlap / closed profile geometry.",
        },
        SchemaDiagnostic {
            code: "#FIT!",
            category: "metrology",
            meaning: "Calibrated printed or machined bore/shaft clearance falls outside the declared fit band.",
            recovery: "Run `parts solve <file> --objective balanced --write` or adjust bore diameter via `parts set <file> <bore_param>=<val>mm --check`.",
        },
        SchemaDiagnostic {
            code: "#CAL!",
            category: "metrology",
            meaning: "Missing, stale, or orientation-mismatched printer calibration coupon for a precision bore.",
            recovery: "Run `parts calibrate generate --format 3mf -o coupon.3mf` and `parts calibrate record ... -o cal.toml`.",
        },
        SchemaDiagnostic {
            code: "#CLASH!",
            category: "geometry",
            meaning: "BVH volumetric interference detected between two parts or hardware SKUs in an assembly.",
            recovery: "Run `parts review <file> --json` to see clashing faces and increase spacing via `parts set <file> ... --check`.",
        },
        SchemaDiagnostic {
            code: "#WALL!",
            category: "manufacturing",
            meaning: "Minimum local wall thickness violates the declared `must wall >= ...` or nozzle extrusion floor.",
            recovery: "Increase wall thickness with `parts set <file> wall=<val>mm --check` or run `parts solve <file> --write`.",
        },
        SchemaDiagnostic {
            code: "#OVERHANG!",
            category: "manufacturing",
            meaning: "Unsupported face overhang exceeds the printer's self-supporting angle or floating island bridge limit.",
            recovery: "Run `parts render <file> --dfm -o dfm.png` to inspect steep overhangs or add chamfers/supports.",
        },
        SchemaDiagnostic {
            code: "#RETAIN!",
            category: "manufacturing",
            meaning: "Hardware retention failure (insufficient heat-set insert boss meat, thread engagement, or fastener head access).",
            recovery: "Increase boss diameter/depth or fastener clearance via `parts set <file> ... --check`.",
        },
        SchemaDiagnostic {
            code: "#STALE!",
            category: "provenance",
            meaning: "Cached DAG build artifact hash does not match the current source graph.",
            recovery: "Re-run `parts check <file> --json` or `parts build <file>` to regenerate fresh geometry.",
        },
        SchemaDiagnostic {
            code: "#APPROX!",
            category: "provenance",
            meaning: "Strict exact-B-rep mode (`--require-exact`) flagged a faceted approximation lacking analytic B-rep topology.",
            recovery: "Replace mesh-only imports with declarative B-rep operations or STEP AP214/AP242 geometry.",
        },
        SchemaDiagnostic {
            code: "#BEND!",
            category: "ecad",
            meaning: "Routed wire harness violates its minimum bend radius (`min_bend`) or sheet-metal bend limit.",
            recovery: "Run `parts harness <file> --json` or `parts unfold <file> --json` to inspect bend geometry.",
        },
        SchemaDiagnostic {
            code: "#CREEPAGE!",
            category: "ecad",
            meaning: "High-voltage copper-to-copper or copper-to-chassis creepage/clearance is below safety threshold.",
            recovery: "Run `parts board <file> --min-creepage 3.0 --json` to locate violating pads/nets.",
        },
        SchemaDiagnostic {
            code: "#SKETCH!",
            category: "geometry",
            meaning: "2D parametric `sketch` constraint system is under-constrained, over-constrained, or failed to converge.",
            recovery: "Add missing dimensional constraints or remove conflicting constraints in the `sketch { ... }` block.",
        },
        SchemaDiagnostic {
            code: "#GOUGE!",
            category: "cam",
            meaning: "CNC dexel stock-removal simulation detected a tool gouge into finished part geometry.",
            recovery: "Run `parts cam <file> --json` and adjust pocket radii, tool diameter, or stock margins.",
        },
        SchemaDiagnostic {
            code: "#CLAMP!",
            category: "cam",
            meaning: "CNC toolpath collides with vise jaws, fixture clamps, or rapid clearance plane.",
            recovery: "Run `parts cam <file> --json` and increase `vise_jaw` clearance or flip setup orientation.",
        },
        SchemaDiagnostic {
            code: "#CHATTER!",
            category: "cam",
            meaning: "Altintas-Budak milling stability lobe check predicts regenerative chatter at the planned axial depth / RPM.",
            recovery: "Run `parts cam <file> --json` and apply `milling_physics.recommended_rpm` or reduce axial depth.",
        },
    ]
}

fn cli_error_codes() -> Vec<SchemaDiagnostic> {
    vec![
        SchemaDiagnostic {
            code: "#RANGE!",
            category: "cli",
            meaning: "Parameter value supplied to `parts set` lies outside the declared `in min..max` range.",
            recovery: "Clamp value into the declared bounds or pass `--force` to override intentionally.",
        },
        SchemaDiagnostic {
            code: "#PARSE!",
            category: "cli",
            meaning: "`.parts` syntax error or invalid numeric literal.",
            recovery: "Inspect the reported `line` in the JSON error envelope and fix syntax.",
        },
        SchemaDiagnostic {
            code: "#IO!",
            category: "cli",
            meaning: "Target file does not exist, cannot be read/written, or already exists without `--force`.",
            recovery: "Verify the file path or run `parts init <file> --template bracket`.",
        },
        SchemaDiagnostic {
            code: "#USAGE!",
            category: "cli",
            meaning: "Invalid CLI flag, missing required argument, or malformed assignment.",
            recovery: "Run `parts schema <command> --json` for exact synopsis and flags.",
        },
    ]
}

pub(super) fn cmd_schema(args: &[String]) -> i32 {
    let mut query: Option<String> = None;
    let mut json = output::has_json_flag(args);

    for arg in args {
        match arg.as_str() {
            "-h" | "--help" => {
                outln!("usage: parts schema [command] [--json]");
                return 0;
            }
            "--json" => json = true,
            a if a.starts_with('-') => {
                return emit_usage_error(
                    json,
                    &format!("unknown option '{a}' for schema"),
                    Some("parts schema [command] [--json]"),
                );
            }
            pos => {
                if query.is_none() {
                    query = Some(pos.to_string());
                } else {
                    return emit_usage_error(
                        json,
                        &format!("unexpected argument '{pos}'"),
                        Some("parts schema [command] [--json]"),
                    );
                }
            }
        }
    }

    let commands = all_schema_commands();
    let diagnostics = all_schema_diagnostics();
    let cli_errors = cli_error_codes();

    if let Some(cmd_name) = query {
        let lower = cmd_name.to_ascii_lowercase();
        let Some(cmd) = commands
            .iter()
            .find(|c| c.name == if lower == "rotor" { "buckle" } else { &lower })
        else {
            let candidates: Vec<&str> = commands.iter().map(|c| c.name).collect();
            let suggestions = suggest_closest(&cmd_name, &candidates, 4);
            return emit_cli_error(
                json,
                "#REF!",
                &format!("unknown command '{cmd_name}'"),
                None,
                &suggestions,
                &["parts schema --json".into()],
            );
        };

        if json {
            let payload = json!({
                "ok": true,
                "version": env!("CARGO_PKG_VERSION"),
                "command": cmd,
                "error_envelope": {
                    "ok": false,
                    "error_code": "#REF!|#UNIT!|#RANGE!|#PARSE!|#IO!|#USAGE!",
                    "message": "human-readable description",
                    "line": "optional 1-based source line",
                    "suggestions": ["closest valid matches"],
                    "next_actions": ["copy-pasteable recovery commands"]
                },
                "cli_error_codes": cli_errors,
            });
            return emit_json(&payload);
        }

        outln!("parts {}  [{}]", cmd.name, cmd.group);
        outln!("  {}", cmd.summary);
        outln!("  Synopsis: {}", cmd.synopsis);
        if !cmd.flags.is_empty() {
            outln!("  Flags:");
            for fl in &cmd.flags {
                outln!("    {:<24} {}", fl.flag, fl.description);
            }
        }
        outln!("  Exit codes:");
        for (k, v) in &cmd.exit_codes {
            outln!("    {k}: {v}");
        }
        if !cmd.json_fields.is_empty() {
            outln!("  JSON fields: {}", cmd.json_fields.join(", "));
        }
        if !cmd.examples.is_empty() {
            outln!("  Examples:");
            for ex in &cmd.examples {
                outln!("    $ {ex}");
            }
        }
        return 0;
    }

    let mut groups = Vec::new();
    for cmd in &commands {
        if !groups.contains(&cmd.group) {
            groups.push(cmd.group);
        }
    }
    if json {
        let payload = json!({
            "ok": true,
            "name": "parts",
            "version": env!("CARGO_PKG_VERSION"),
            "env_vars": [
                {
                    "name": "PARTS_JSON",
                    "values": "1|true|yes|on",
                    "description": "Auto-enable machine-readable JSON output and structured JSON error envelopes."
                }
            ],
            "groups": groups,
            "commands": commands,
            "diagnostics": diagnostics,
            "cli_error_codes": cli_errors,
        });
        return emit_json(&payload);
    }

    outln!(
        "parts {} — Offline CLI & Physical Diagnostic Schema",
        env!("CARGO_PKG_VERSION")
    );
    outln!("  Set PARTS_JSON=1 to auto-enable JSON output across commands.");
    for group in groups {
        outln!("\n{group}:");
        for cmd in commands.iter().filter(|c| c.group == group) {
            outln!("  {:<12} {}", cmd.name, cmd.summary);
        }
    }
    outln!("\nPhysical Diagnostic Codes ({}):", diagnostics.len());
    for d in &diagnostics {
        outln!("  {:<11} {:<14} {}", d.code, d.category, d.meaning);
    }
    outln!("\nRun `parts schema <command> --json` for full flag & JSON field details.");
    0
}

// ============================================================================
// 4. `parts init`
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum InitTemplate {
    Bracket,
    Enclosure,
    Mechanism,
    Cnc,
    Mechatronic,
}

impl InitTemplate {
    const ALL_NAMES: &'static [&'static str] =
        &["bracket", "enclosure", "mechanism", "cnc", "mechatronic"];

    fn parse(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "bracket" => Some(Self::Bracket),
            "enclosure" => Some(Self::Enclosure),
            "mechanism" => Some(Self::Mechanism),
            "cnc" => Some(Self::Cnc),
            "mechatronic" => Some(Self::Mechatronic),
            _ => None,
        }
    }

    fn as_str(self) -> &'static str {
        match self {
            Self::Bracket => "bracket",
            Self::Enclosure => "enclosure",
            Self::Mechanism => "mechanism",
            Self::Cnc => "cnc",
            Self::Mechatronic => "mechatronic",
        }
    }

    fn source(self, title: &str) -> String {
        match self {
            Self::Bracket => format!(
                r##"parts 1

# Calibrated PETG Mounting Bracket
name     = "{title}"
printer  = "Bambu Lab P1S"
material = "PETG"
nozzle   = 0.4 mm
layer    = 0.20 mm

param width     = 64.0 mm in 48.0..96.0 step 2.0 "Bracket length"
param depth     = 26.0 mm in 18.0..42.0 step 1.0 "Bracket width"
param thickness = 10.0 mm in 6.0..18.0  step 0.5 "Plate thickness"
param pitch     = 44.0 mm in 30.0..72.0 step 2.0 "Mounting hole pitch"

part bracket {{
  process = "print"
  material = "PETG"
  color = "#49708a"
  made by print(walls: 4, infill: 40%, supports: false)
  solid = extrude(rounded_rect(width, depth, 4 mm), thickness)
    |> bore(8.0 mm, at: (0 mm, 0 mm), depth: through)
    |> bore(4.4 mm, at: (-pitch / 2, 0 mm), depth: through)
    |> bore(4.4 mm, at: ( pitch / 2, 0 mm), depth: through)
  bed on bracket.bottom
  seam away from bracket.outer[0]
}}

must watertight(bracket)
must wall >= 2.0 mm
must hold 25 N on bracket.top, safety_factor: 2.0
"##
            ),
            Self::Enclosure => format!(
                r##"parts 1

# Two-Piece Parametric Electronics Enclosure
name     = "{title}"
printer  = "Bambu Lab P1S"
material = "PETG"
nozzle   = 0.4 mm
layer    = 0.20 mm

param length = 84.0 mm in 60.0..140.0 step 2.0 "Outer length"
param width  = 56.0 mm in 40.0..100.0 step 2.0 "Outer width"
param height = 24.0 mm in 16.0..48.0  step 1.0 "Base shell height"
param wall   = 3.0 mm  in 2.0..5.0    step 0.2 "Shell wall thickness"

part base {{
  process = "print"
  material = "PETG"
  color = "#3d5a80"
  made by print(walls: 4, infill: 25%, supports: false)
  solid = box(length, width, height)
    |> shell(wall, wall)
  bed on base.bottom
}}

part lid {{
  process = "print"
  material = "PETG"
  color = "#548c7e"
  made by print(walls: 3, infill: 25%, supports: false)
  solid = extrude(rounded_rect(length, width, 3 mm), wall + 1.0 mm)
    |> bore(3.4 mm, at: (-length / 2 + 7 mm, -width / 2 + 7 mm), depth: through)
    |> bore(3.4 mm, at: ( length / 2 - 7 mm, -width / 2 + 7 mm), depth: through)
    |> bore(3.4 mm, at: ( length / 2 - 7 mm,  width / 2 - 7 mm), depth: through)
    |> bore(3.4 mm, at: (-length / 2 + 7 mm,  width / 2 - 7 mm), depth: through)
  bed on lid.bottom
}}

assembly enclosure_asm {{
  place base at (0 mm, 0 mm, 0 mm)
  mate lid.bottom to base.rim gap: 0.25 mm
}}

must watertight(base, lid)
must no_clash(enclosure_asm)
must wall >= 2.0 mm
"##
            ),
            Self::Mechanism => format!(
                r##"parts 1

# Parametric Involute Gear & Carrier Mechanism
name     = "{title}"
printer  = "Bambu Lab P1S"
material = "PA12-CF"
nozzle   = 0.4 mm
layer    = 0.20 mm

param carrier_d = 54.0 mm in 44.0..72.0 step 2.0 "Carrier plate diameter"
param carrier_t = 6.0 mm  in 4.0..10.0  step 0.5 "Carrier plate thickness"
param gear_h    = 10.0 mm in 6.0..16.0  step 1.0 "Gear face width"

part carrier {{
  process = "print"
  material = "PA12-CF"
  color = "#3b4754"
  made by print(walls: 4, infill: 40%, supports: false)
  solid = extrude(circle(carrier_d) - circle(6.4 mm), carrier_t)
    |> bore(4.4 mm, at: (18 mm, 0 mm), depth: through)
    |> bore(4.4 mm, at: (-9 mm, 15.588 mm), depth: through)
    |> bore(4.4 mm, at: (-9 mm, -15.588 mm), depth: through)
  bed on carrier.bottom
}}

part drive_gear {{
  process = "sheet"
  material = "5052-H32 Aluminum Sheet"
  color = "#b5bec7"
  solid = extrude(gear(teeth: 18, module: 1.5 mm, bore: 6 mm), gear_h)
}}

assembly mech_asm {{
  place carrier at (0 mm, 0 mm, 0 mm)
  mate drive_gear.bottom to carrier.top gap: 0.4 mm
  joint drive = revolute(carrier, drive_gear, axis: z, origin: (0 mm, 0 mm, carrier_t), range: 0 deg..360 deg)
}}

must watertight(carrier, drive_gear)
must no_clash(mech_asm)
must wall >= 2.0 mm
"##
            ),
            Self::Cnc => format!(
                r##"parts 3

# 3-Axis 6061-T6 Aluminum CNC Mounting Plate
part "{title}"
material = "6061-T6 Aluminum"
printer  = "3-Axis CNC"
nozzle   = 0.4 mm
layer    = 0.20 mm

param plate_w      = 96.0 mm in 72.0..140.0 step 2.0 "Plate length"
param plate_d      = 48.0 mm in 36.0..72.0  step 2.0 "Plate width"
param plate_t      = 10.0 mm in 8.0..18.0   step 1.0 "Plate thickness"
param pocket_depth = 4.0 mm  in 2.0..6.0    step 0.5 "Weight-relief pocket depth"

part cnc_plate {{
  process: cnc
  material "6061-T6 Aluminum"
  color "#9aa7b4"
  solid = extrude(rounded_rect(plate_w, plate_d, 6 mm), plate_t)
    |> pocket(rounded_rect(26 mm, 18 mm, 4 mm) |> translate(-20 mm, 0 mm), depth: pocket_depth)
    |> pocket(rounded_rect(26 mm, 18 mm, 4 mm) |> translate( 20 mm, 0 mm), depth: pocket_depth)
    |> bore(4.5 mm, at: (-38 mm, -15 mm), depth: through)
    |> bore(4.5 mm, at: ( 38 mm, -15 mm), depth: through)
    |> bore(4.5 mm, at: ( 38 mm,  15 mm), depth: through)
    |> bore(4.5 mm, at: (-38 mm,  15 mm), depth: through)
}}

cam {{ post: grbl, stock_margin: 2 mm, vise_jaw: 8 mm }}

must watertight(cnc_plate)
must wall >= 2.0 mm
must pass cam
must avoid gouge
"##
            ),
            Self::Mechatronic => format!(
                r##"parts 1

# Forced-Air Mechatronic Controller Pod (Shell + PCB + CNC Heatsink)
name     = "{title}"
printer  = "Bambu Lab P1S + 3-Axis CNC"
material = "PETG"
nozzle   = 0.4 mm
layer    = 0.20 mm

param shell_w  = 92.0 mm in 76.0..120.0 step 2.0 "Pod outer length"
param shell_d  = 64.0 mm in 52.0..88.0  step 2.0 "Pod outer width"
param wall     = 3.0 mm  in 2.2..5.0    step 0.2 "Shell wall thickness"
param sink_h   = 10.0 mm in 6.0..18.0   step 1.0 "Aluminum heatsink height"

part pod_shell {{
  process = "print"
  material = "PETG"
  color = "#49708a"
  made by print(walls: 4, infill: 30%, supports: false)
  solid = box(shell_w, shell_d, 24 mm)
    |> shell(wall, wall)
  bed on pod_shell.bottom
}}

part ctrl_pcb {{
  process = "pcb"
  color = "#2f7d4d"
  solid = box(76 mm, 48 mm, 1.6 mm)
}}

part al_heatsink {{
  process = "cnc"
  material = "6061-T6 Aluminum"
  color = "#b8c2cc"
  solid = box(38 mm, 32 mm, sink_h)
}}

assembly pod_asm {{
  place pod_shell at (0 mm, 0 mm, 0 mm)
  place ctrl_pcb at (0 mm, 0 mm, 4.0 mm)
  mate al_heatsink.bottom to ctrl_pcb.top gap: 0.4 mm
}}

heat 10 W on ctrl_pcb.top
fan 4010 on pod_shell.front, flow: 6.0 cfm

must watertight(pod_shell, ctrl_pcb, al_heatsink)
must no_clash(pod_asm)
must wall >= 2.0 mm
must keep ctrl_pcb.top below 75 C
"##
            ),
        }
    }
}

fn title_from_path(path: &Path) -> String {
    let stem = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("Part Design");
    stem.split(['-', '_', ' '])
        .filter(|w| !w.is_empty())
        .map(|w| {
            let mut chars = w.chars();
            match chars.next() {
                Some(first) => first.to_ascii_uppercase().to_string() + chars.as_str(),
                None => String::new(),
            }
        })
        .collect::<Vec<_>>()
        .join(" ")
}

pub(super) fn cmd_init(args: &[String]) -> i32 {
    let mut path_arg: Option<String> = None;
    let mut template = InitTemplate::Bracket;
    let mut force = false;
    let mut json = output::has_json_flag(args);

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--template=") {
            match InitTemplate::parse(val) {
                Some(t) => template = t,
                None => {
                    let suggestions = suggest_closest(val, InitTemplate::ALL_NAMES, 3);
                    return emit_cli_error(
                        json,
                        "#USAGE!",
                        &format!(
                            "unknown --template '{val}' (expected bracket|enclosure|mechanism|cnc|mechatronic)"
                        ),
                        None,
                        &suggestions,
                        &["parts schema init --json".into()],
                    );
                }
            }
            i += 1;
            continue;
        }
        match arg {
            "-h" | "--help" => {
                outln!(
                    "usage: parts init <path.parts> [--template bracket|enclosure|mechanism|cnc|mechatronic] [--force] [--json]"
                );
                return 0;
            }
            "--template" | "-t" => {
                let Some(val) = args.get(i + 1) else {
                    return emit_usage_error(
                        json,
                        "--template requires a value (bracket|enclosure|mechanism|cnc|mechatronic)",
                        None,
                    );
                };
                match InitTemplate::parse(val) {
                    Some(t) => template = t,
                    None => {
                        let suggestions = suggest_closest(val, InitTemplate::ALL_NAMES, 3);
                        return emit_cli_error(
                            json,
                            "#USAGE!",
                            &format!(
                                "unknown --template '{val}' (expected bracket|enclosure|mechanism|cnc|mechatronic)"
                            ),
                            None,
                            &suggestions,
                            &["parts schema init --json".into()],
                        );
                    }
                }
                i += 2;
            }
            "--force" => {
                force = true;
                i += 1;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                return emit_usage_error(
                    json,
                    &format!("unknown option '{a}' for init"),
                    Some(
                        "parts init <path.parts> [--template bracket|enclosure|mechanism|cnc|mechatronic] [--force] [--json]",
                    ),
                );
            }
            pos => {
                if path_arg.is_none() {
                    path_arg = Some(pos.to_string());
                } else {
                    return emit_usage_error(
                        json,
                        &format!("unexpected argument '{pos}'"),
                        Some("parts init <path.parts> [--template ...] [--force] [--json]"),
                    );
                }
                i += 1;
            }
        }
    }

    let Some(path_str) = path_arg else {
        return emit_usage_error(
            json,
            "missing required <path.parts> argument",
            Some(
                "parts init <path.parts> [--template bracket|enclosure|mechanism|cnc|mechatronic] [--force] [--json]",
            ),
        );
    };

    let dest = PathBuf::from(&path_str);
    let q = shell_quote_arg(&path_str);
    if dest.exists() && !force {
        return emit_cli_error(
            json,
            "#IO!",
            &format!(
                "file already exists: {} (pass --force to overwrite)",
                dest.display()
            ),
            None,
            &[],
            &[
                format!("parts init {q} --template {} --force", template.as_str()),
                format!("parts review {q} --json"),
            ],
        );
    }

    let title = title_from_path(&dest);
    let source = template.source(&title);

    if let Some(parent) = dest.parent()
        && !parent.as_os_str().is_empty()
        && let Err(e) = std::fs::create_dir_all(parent)
    {
        return emit_load_error(
            json,
            &path_str,
            &format!("failed to create {}: {e}", parent.display()),
        );
    }
    if let Err(e) = std::fs::write(&dest, source.as_bytes()) {
        return emit_load_error(
            json,
            &path_str,
            &format!("failed to write {}: {e}", dest.display()),
        );
    }

    let params: Vec<String> = parts_lang::parse_parts(&source, Some(&dest))
        .map(|d| d.params.into_iter().map(|p| p.name).collect())
        .unwrap_or_default();

    let next_actions = vec![
        format!("parts review {q} --json"),
        format!("parts check {q} --strict --json"),
        format!("parts render {q} --views quad -o preview.png"),
    ];

    if json {
        let payload = json!({
            "ok": true,
            "file": path_str,
            "template": template.as_str(),
            "title": title,
            "params": params,
            "next_actions": next_actions,
        });
        return emit_json(&payload);
    }

    outln!(
        "Created {} (template: {}, {} params)",
        dest.display(),
        template.as_str(),
        params.len()
    );
    outln!("  Next: {}", next_actions[0]);
    0
}
