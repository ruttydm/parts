#![forbid(unsafe_code)]

//! 53-tool stdio JSON-RPC 2.0 MCP server (`parts mcp`, protocol `2024-11-05`).
//!
//! Exposes `parts_check`, `parts_inspect`, `parts_render`, `parts_diff`, `parts_notes`,
//! `parts_try`, `parts_cnc`, `parts_unfold`, `parts_optimize`, `parts_multiphysics`,
//! `parts_measure`, `parts_drawing`, `parts_cam`, `parts_solve`, `parts_decompile`,
//! `parts_board`, `parts_review`, `parts_set` and the tooling and frontier verbs directly over newline-delimited
//! stdin/stdout with zero external transport dependencies.

use crate::cli::agent::{build_review_payload, execute_set_params, parse_set_assignment};
use crate::cli::{
    FEA_PROVENANCE_NOTE, OrientationArg, caliper_measurement_json, fea_summary_json,
    load_git_head_mesh, load_model_for_cli_at, parse_cnc_fit_arg, parse_cnc_material,
    parse_cnc_mode, parse_filament_kind, parse_print_orientation, parse_sheet_material,
    resolve_model_disk_path,
};
use crate::multiphysics;
use crate::theme::ThemePreset;
use parts_fab::{DrawingOptions, DrawingPaperSize, ProjectionAngle};
use parts_geom::{SceneMesh, SurfaceKind};
use parts_lang::{ModelKind, PartDoc, ReviewPin, SidecarView};
use parts_proof::{CncDfmConfig, CncMachineMode};
use parts_sim::{FeaConfig, FilamentKind, MfgFilter, PrintOrientation, SimInputs};
use parts_view::{HeadlessRenderOpts, RenderMode, SectionAxis, ViewPreset};
use serde_json::{Map, Value, json};
use std::collections::{BTreeMap, HashSet};
use std::io::{self, BufRead, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;

pub const PROTOCOL_VERSION: &str = "2024-11-05";
const SERVER_NAME: &str = "parts";
const SERVER_VERSION: &str = env!("CARGO_PKG_VERSION");

/// Runs the newline-delimited stdio JSON-RPC 2.0 MCP loop until stdin closes.
pub fn serve_stdio() -> i32 {
    let stdin = io::stdin();
    let stdout = io::stdout();
    serve_io(stdin.lock(), stdout.lock())
}

/// Runs the MCP JSON-RPC 2.0 loop over arbitrary `BufRead` / `Write` streams (testable).
pub fn serve_io<R: BufRead, W: Write>(reader: R, mut writer: W) -> i32 {
    for line_res in reader.lines() {
        let Ok(line) = line_res else {
            return 2;
        };
        if let Some(resp) = handle_jsonrpc_line(&line) {
            if let Err(e) = writeln!(writer, "{resp}") {
                return if e.kind() == io::ErrorKind::BrokenPipe {
                    0
                } else {
                    2
                };
            }
            if let Err(e) = writer.flush() {
                return if e.kind() == io::ErrorKind::BrokenPipe {
                    0
                } else {
                    2
                };
            }
        }
    }
    0
}

/// Processes one newline-delimited JSON-RPC 2.0 message.
/// Returns `None` for blank lines and notifications (no `"id"` or `notifications/*`).
pub fn handle_jsonrpc_line(line: &str) -> Option<String> {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return None;
    }

    let req: Value = match serde_json::from_str(trimmed) {
        Ok(v) => v,
        Err(e) => {
            return Some(jsonrpc_error(
                Value::Null,
                -32700,
                format!("Parse error: {e}"),
            ));
        }
    };

    let Some(obj) = req.as_object() else {
        return Some(jsonrpc_error(
            Value::Null,
            -32600,
            "Invalid Request: expected JSON object".into(),
        ));
    };

    let id = obj.get("id").cloned();
    if obj.get("jsonrpc").and_then(Value::as_str) != Some("2.0") {
        return Some(jsonrpc_error(
            id.unwrap_or(Value::Null),
            -32600,
            "Invalid Request: missing or unsupported jsonrpc version (expected \"2.0\")".into(),
        ));
    }

    let Some(method) = obj.get("method").and_then(Value::as_str) else {
        return Some(jsonrpc_error(
            id.unwrap_or(Value::Null),
            -32600,
            "Invalid Request: missing string method".into(),
        ));
    };

    // Notifications never elicit a response.
    if method == "notifications/initialized" || method.starts_with("notifications/") || id.is_none()
    {
        return None;
    }
    let id = id.expect("checked Some above");
    let params = obj.get("params");

    let response = match method {
        "initialize" => jsonrpc_ok(
            id,
            json!({
                "protocolVersion": PROTOCOL_VERSION,
                "capabilities": {
                    "tools": {}
                },
                "serverInfo": {
                    "name": SERVER_NAME,
                    "version": SERVER_VERSION
                }
            }),
        ),
        "ping" => jsonrpc_ok(id, json!({})),
        "tools/list" => jsonrpc_ok(
            id,
            json!({
                "tools": tool_definitions()
            }),
        ),
        "tools/call" => handle_tools_call(id, params),
        other => jsonrpc_error(id, -32601, format!("Method not found: {other}")),
    };

    Some(response)
}

/// Returns the JSON Schema definitions for all 53 MCP verbs.
pub fn tool_definitions() -> Value {
    let params_schema = json!({
        "type": "object",
        "description": "Optional bounded parameter overrides as key -> numeric value (in model units).",
        "additionalProperties": { "type": "number" }
    });

    let mut tools = json!([
        {
            "name": "parts_check",
            "description": "Compile a `.parts` (or external CAD) file and run calibrated physical proofs (#SOLID!, #CAL!, #FIT!, #WALL!, #CLASH!, #OVERHANG!).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample (`bearing-block`, `cable-clip`, `electronics-enclosure`, `geared-latch`)."
                    },
                    "strict": {
                        "type": "boolean",
                        "description": "Treat warnings as check failures (default: false)."
                    },
                    "cal": {
                        "type": "string",
                        "description": "Optional path to a dated printer calibration TOML file (`parts calibrate record`)."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_inspect",
            "description": "Inspect exact named faces, bores, bounding box, mass, parts, and parameters for a model or single semantic face.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample."
                    },
                    "face": {
                        "type": "string",
                        "description": "Optional semantic face path (e.g. `housing.seat`) to inspect in detail."
                    },
                    "features": {
                        "type": "boolean",
                        "description": "Run automatic mechanical feature recognition (bores, counterbores, bosses, datums, pockets; enabled automatically on external `.step`/`.stp` files)."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_render",
            "description": "Render a headless `wgpu` PNG via the shared desktop viewport (single view or 2x2 quad, DFM overhang heatmap, 3D spatial diff, 3D orthotropic H8 FEA stress heatmap, section cut, explode).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample."
                    },
                    "views": {
                        "type": "string",
                        "enum": ["iso", "front", "right", "top", "quad"],
                        "description": "Camera preset or 2x2 quad engineering sheet (default: `iso`)."
                    },
                    "dfm": {
                        "type": "boolean",
                        "description": "Enable overhang / DFM heatmap overlay (default: false)."
                    },
                    "changes": {
                        "type": "boolean",
                        "description": "Enable 3D spatial diff shading: green=added, red=removed, amber=shifted (default: false)."
                    },
                    "fea": {
                        "type": "boolean",
                        "description": "Run live orthotropic H8 FEA and render 3D von Mises stress heatmap (default: false)."
                    },
                    "thermal": {
                        "type": "boolean",
                        "description": "Run coupled 3D FVM Conjugate Heat Transfer and render temperature heatmap (default: false)."
                    },
                    "flow": {
                        "type": "boolean",
                        "description": "Run 3D D3Q19 LBM CFD and render airflow velocity field (default: false)."
                    },
                    "modal": {
                        "type": "boolean",
                        "description": "Run Lanczos modal vibration analysis and render fundamental mode shape (default: false)."
                    },
                    "topo": {
                        "type": "boolean",
                        "description": "Run overhang-aware SIMP topology optimization and render 3D load-path density colormap (default: false)."
                    },
                    "optimize": {
                        "type": "boolean",
                        "description": "Alias for `topo`: run SIMP topology optimization and render load-path density colormap (default: false)."
                    },
                    "cam_sim": {
                        "type": "number",
                        "description": "Optional CNC stock-removal simulation progress in 0.0..1.0 to render 3D dexel stock & colored toolpaths."
                    },
                    "latch": {
                        "type": "number",
                        "description": "Optional articulation angle in degrees for hinged/geared mechanisms (default: 0.0)."
                    },
                    "section": {
                        "type": "string",
                        "enum": ["none", "x", "y", "z"],
                        "description": "Cross-section plane axis (default: `none`)."
                    },
                    "explode": {
                        "type": "number",
                        "description": "Exploded assembly factor in 0.0..2.0 (default: 0.0)."
                    },
                    "theme": {
                        "type": "string",
                        "description": "Studio theme preset (`omarchy`, `graphite`, `gruvbox`, `latte`, `rose-pine`; default: `graphite`)."
                    },
                    "out": {
                        "type": "string",
                        "description": "Output PNG path (defaults to a deterministic temp file path if omitted)."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_diff",
            "description": "Compute face-by-face, bore-shift, volume, mass, and bounding-box spatial diff against a baseline model or default parameters, optionally rendering a green/red/amber diff PNG.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Target `.parts`, `.part`, or external CAD model path (or built-in sample)."
                    },
                    "against": {
                        "type": "string",
                        "description": "Optional baseline file path or `HEAD` to diff against (defaults to baseline parameters of `file`)."
                    },
                    "params": params_schema,
                    "out": {
                        "type": "string",
                        "description": "Optional output PNG path to render the spatial diff (green/red/amber)."
                    }
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_notes",
            "description": "List or add named-face 3D viewport review pins persisted in the model's `.view.toml` sidecar.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts` or external CAD file (or built-in sample)."
                    },
                    "action": {
                        "type": "string",
                        "enum": ["list", "add"],
                        "description": "Whether to list existing review pins or add a new pin (default: `list`)."
                    },
                    "face": {
                        "type": "string",
                        "description": "Semantic face path (required when `action` is `add`)."
                    },
                    "text": {
                        "type": "string",
                        "description": "Review note text (required when `action` is `add`)."
                    },
                    "author": {
                        "type": "string",
                        "description": "Optional pin author label (default: `agent`)."
                    }
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_try",
            "description": "Run 120 Hz XPBD mechanism playback (Featherstone gear coupling, tipping stability, snap-fit strain, swept clearance) and pure-Rust matrix-free orthotropic H8 FEA, optionally rendering a 3D FEA stress heatmap PNG.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample (`bearing-block`, `cable-clip`, `electronics-enclosure`, `geared-latch`)."
                    },
                    "load_n": {
                        "type": "number",
                        "description": "Applied load in Newtons (default: 35.0)."
                    },
                    "latch_deg": {
                        "type": "number",
                        "description": "Articulation angle in degrees (default: 0.0)."
                    },
                    "creep_hours": {
                        "type": "number",
                        "description": "Sustained load creep duration in hours (default: 0.0)."
                    },
                    "material": {
                        "type": "string",
                        "enum": ["pla", "petg", "asa", "pa12cf", "al6061"],
                        "description": "Optional material override (`pla`, `petg`, `asa`, `pa12cf`, `al6061`)."
                    },
                    "orientation": {
                        "type": "string",
                        "enum": ["upright", "flat-x", "flat-y", "compare"],
                        "description": "Print build orientation or `compare` all 3 axes (default: `upright`)."
                    },
                    "infill": {
                        "type": "number",
                        "description": "Infill density in 0.0..1.0 (default: 1.0)."
                    },
                    "walls": {
                        "type": "integer",
                        "description": "Outer wall perimeter loops (default: 3)."
                    },
                    "out": {
                        "type": "string",
                        "description": "Optional output PNG path to render the 3D FEA von Mises stress heatmap."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_cnc",
            "description": "Run CNC 3-axis / 3-axis-flip / 3+2 / 5-axis tool-accessibility DFM, internal corner fillet checks, pocket L/D reach, thin metal walls, and ISO 286-1/2 hole/shaft fit checks.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample (`servo-bracket`, `bearing-block`, etc.)."
                    },
                    "mode": {
                        "type": "string",
                        "enum": ["3axis", "3axis-flip", "3plus2", "5axis"],
                        "description": "CNC machine kinematic mode (default: `3plus2` for servo-bracket, `3axis` otherwise)."
                    },
                    "material": {
                        "type": "string",
                        "enum": ["al6061", "al7075", "ss304", "steel1018", "brass360", "delrin"],
                        "description": "CNC stock material (default: `al6061`)."
                    },
                    "tool_d": {
                        "type": "number",
                        "description": "Minimum endmill diameter in mm (default: 3.0)."
                    },
                    "fits": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Optional list of ISO 286 fits as `<face:diam_mm:spec>`, e.g. `[\"cnc_base.bearing_bore:20.0:H7/g6\"]`."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_unfold",
            "description": "Unfold sheet-metal flat pattern with exact K-factor bend allowance/deduction, SendCutSend DFM checks, and optional AutoCAD DXF R12 and 1:1 printable PDF cut template export.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, or built-in sample (`servo-bracket`, `electronics-enclosure`, etc.)."
                    },
                    "material": {
                        "type": "string",
                        "enum": ["al5052", "al6061", "steel", "ss304", "brass", "copper"],
                        "description": "Sheet-metal alloy (default: `al5052`)."
                    },
                    "thickness": {
                        "type": "number",
                        "description": "Optional sheet thickness override in mm."
                    },
                    "k_factor": {
                        "type": "number",
                        "description": "Optional neutral-axis K-factor override (0.1..0.9)."
                    },
                    "format": {
                        "type": "string",
                        "enum": ["dxf", "pdf", "both"],
                        "description": "Flat-pattern export format (default: `both`)."
                    },
                    "out": {
                        "type": "string",
                        "description": "Optional output file path or directory."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_optimize",
            "description": "Run manufacturing-aware SIMP topology & graded-infill optimization with print overhang (`45°`) or 3-axis CNC filters and parametric rib recommendations.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample (`bearing-block`, `actuator-pod`, etc.)."
                    },
                    "vol_frac": {
                        "type": "number",
                        "description": "Target physical volume fraction in 0.15..0.90 (default: 0.45)."
                    },
                    "mfg_filter": {
                        "type": "string",
                        "enum": ["overhang", "cnc-3axis", "free"],
                        "description": "Manufacturing constraint filter (default: `overhang`)."
                    },
                    "overhang_deg": {
                        "type": "number",
                        "description": "Max self-supporting overhang angle in degrees when `mfg_filter` is `overhang` (default: 45.0)."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_multiphysics",
            "description": "Run v2.0 multi-physics solvers: adjoint parametric gradients, coupled FVM CHT thermal + D3Q19 LBM CFD (wgpu compute), Biot-Savart magnetics, Lanczos modal + Klipper Input Shaper, 14-orientation drop test, Monte Carlo stackup, toolpath-exact FEA, nonlinear snap-fit/hinge/buckling/flange, and print warpage.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample (`actuator-pod`, `cable-clip`, `bearing-block`, etc.)."
                    },
                    "load_n": {
                        "type": "number",
                        "description": "Optional applied load in Newtons (defaults to model `must hold` load or 35 N)."
                    },
                    "gradients": {
                        "type": "boolean",
                        "description": "Run adjoint parametric sensitivity ranking (`dSF/dp`, `dMass/dp`, `sf_per_gram`)."
                    },
                    "thermal": {
                        "type": "boolean",
                        "description": "Run coupled 3D FVM Conjugate Heat Transfer + wgpu thermal kernel."
                    },
                    "cfd": {
                        "type": "boolean",
                        "description": "Run 3D D3Q19 LBM duct CFD + wgpu LBM kernel."
                    },
                    "magnet": {
                        "type": "boolean",
                        "description": "Run Biot-Savart / method-of-images magnet pull force & Hall trigger gap."
                    },
                    "modal": {
                        "type": "boolean",
                        "description": "Run Lanczos modal vibration (`f1..f10`) + Klipper Input Shaper tuning."
                    },
                    "drop_m": {
                        "type": "number",
                        "description": "Optional drop height in meters for 14-orientation Velocity-Verlet drop test (e.g. 1.5)."
                    },
                    "montecarlo_n": {
                        "type": "integer",
                        "description": "Optional Monte Carlo tolerance + CTE stackup sample count (e.g. 1000)."
                    },
                    "toolpath_exact": {
                        "type": "boolean",
                        "description": "Slice via `parts-fab` and run toolpath-exact anisotropic H8 FEA."
                    },
                    "nonlinear": {
                        "type": "boolean",
                        "description": "Run Riks snap-fit + J2 plasticity, TPU hinge, buckling, and VDI 2230 bolted flange contact."
                    },
                    "warp": {
                        "type": "boolean",
                        "description": "Predict layer-by-layer thermal print warpage and corner lift."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_measure",
            "description": "Measure exact 3D plane-to-plane, cylinder-to-cylinder (pitch, coaxiality, bore diameters, wall clearance), cylinder-to-plane, or BVH surface-to-surface distances between two semantic CAD faces, optionally rendering an amber 3D caliper overlay PNG.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample."
                    },
                    "face_a": {
                        "type": "string",
                        "description": "First semantic face selector (e.g. `housing.mounts[left]`)."
                    },
                    "face_b": {
                        "type": "string",
                        "description": "Second semantic face selector (e.g. `housing.mounts[right]`)."
                    },
                    "views": {
                        "type": "string",
                        "enum": ["iso", "front", "right", "top", "quad"],
                        "description": "Optional camera preset when `out` is provided (default: `iso`)."
                    },
                    "theme": {
                        "type": "string",
                        "description": "Optional studio theme preset (default: `graphite`)."
                    },
                    "out": {
                        "type": "string",
                        "description": "Optional PNG path to render the 3D amber caliper overlay."
                    },
                    "params": params_schema
                },
                "required": ["file", "face_a", "face_b"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_drawing",
            "description": "Generate an ISO 128 / ASME Y14.5 2D dimensioned multi-view engineering shop drawing PDF (A3/A4, third/first angle, BVH hidden-line removal, outer dimensions, ISO 286 bore callouts, GD&T datums, BOM & title block).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample."
                    },
                    "paper": {
                        "type": "string",
                        "enum": ["a3", "a4"],
                        "description": "Sheet paper size in landscape orientation (default: `a3`)."
                    },
                    "projection": {
                        "type": "string",
                        "enum": ["third", "first"],
                        "description": "Orthographic projection convention: ASME `third` or ISO `first` (default: `third`)."
                    },
                    "rev": {
                        "type": "string",
                        "description": "Drawing revision string in the title block (default: `A`)."
                    },
                    "include_hidden": {
                        "type": "boolean",
                        "description": "Draw BVH-classified dashed hidden internal edges (default: true)."
                    },
                    "out": {
                        "type": "string",
                        "description": "Optional output PDF path (defaults to a deterministic temp file path if omitted)."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_cam",
            "description": "Plan 3-axis / indexed CNC CAM operations (Facing, AdaptivePocket, ContourFinish, HelicalBore, PeckDrill, EdgeChamfer), run dexel gouge/clamp verification and Altintas-Budak milling chatter physics, and optionally export G-code + setup sheet.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample (`servo-bracket`, `rover-actuator`, etc.)."
                    },
                    "post": {
                        "type": "string",
                        "enum": ["grbl", "linuxcnc", "haas", "fanuc"],
                        "description": "CNC post-processor dialect (defaults to model `cam { post: ... }` or `linuxcnc`)."
                    },
                    "step": {
                        "type": "number",
                        "description": "Optional simulation progress in 0.0..1.0 to sample dexel removed/rest volume."
                    },
                    "out": {
                        "type": "string",
                        "description": "Optional output `.nc` G-code path."
                    },
                    "setup_sheet": {
                        "type": "string",
                        "description": "Optional output Markdown setup sheet path."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_solve",
            "description": "Autonomously optimize bounded `.parts` parameters against declared `must` proofs, structural safety factor, thermal/modal limits, and mass/cost objectives, returning the winning parameter set and Pareto frontier.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts` or built-in sample (`bearing-block`, `rover-actuator`, etc.)."
                    },
                    "objective": {
                        "type": "string",
                        "enum": ["mass", "cost", "sf", "balanced"],
                        "description": "Optimization objective (default: `mass`)."
                    },
                    "max_evals": {
                        "type": "integer",
                        "description": "Maximum physics/proof evaluation budget (default: 80)."
                    },
                    "write": {
                        "type": "boolean",
                        "description": "Write converged winning parameter values back into `<file>` preserving formatting and comments (default: false)."
                    }
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_decompile",
            "description": "Decompile an external STEP AP214/AP242 file into clean, compiling parametric `.parts 3` source code with automatic bore, boss, pocket, and fillet feature recognition.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to a `.step` / `.stp` CAD file."
                    },
                    "out": {
                        "type": "string",
                        "description": "Optional output `.parts` file path."
                    },
                    "title": {
                        "type": "string",
                        "description": "Optional part title for generated `.parts` header."
                    },
                    "material": {
                        "type": "string",
                        "description": "Optional material name for generated `.parts` header."
                    },
                    "printer": {
                        "type": "string",
                        "description": "Optional printer/process profile for generated `.parts` header."
                    }
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_board",
            "description": "Inspect raw KiCad `.kicad_pcb` files or `.parts` files declaring `board \"...\"`: board envelope, mounting holes, components, external port cutout envelopes, thermal IC heat sources, and high-voltage `#CREEPAGE!` verification.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to a `.kicad_pcb` file or `.parts` file with `board \"...\"`."
                    },
                    "min_creepage": {
                        "type": "number",
                        "description": "Minimum high-voltage copper creepage/clearance in mm (default: 2.5)."
                    }
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_review",
            "description": "One-shot agent engineering briefing combining review pins from `.view.toml`, failing/warning checks with source lines, declared parameters, git/baseline diff, top adjoint parametric sensitivity levers, and copy-pasteable `next_actions`.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Path to `.parts`, `.part`, `.step`, `.3mf`, `.stl`, or built-in sample."
                    },
                    "cal": {
                        "type": "string",
                        "description": "Optional path to a dated printer calibration TOML file."
                    },
                    "params": params_schema
                },
                "required": ["file"],
                "additionalProperties": false
            }
        },
        {
            "name": "parts_set",
            "description": "Surgically mutate one or more bounded `.parts` parameters preserving comments and range declarations, validating existence (`#REF!` with suggestions), unit compatibility (`#UNIT!`), and bounds (`#RANGE!` unless `force: true`), optionally running before/after proof checks (`check: true`).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "file": {
                        "type": "string",
                        "description": "Writable path to a `.parts` file on disk."
                    },
                    "assignments": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Optional list of `name=value[unit]` strings, e.g. `[\"wall=5.5mm\", \"pitch=56mm\"]`."
                    },
                    "params": {
                        "type": "object",
                        "description": "Optional map of parameter name -> numeric value or string with unit (e.g. `{\"wall\": \"5.5mm\"}` or `{\"wall\": 5.5}`).",
                        "additionalProperties": { "type": ["number", "string"] }
                    },
                    "force": {
                        "type": "boolean",
                        "description": "Allow values outside declared `in min..max` range (default: false)."
                    },
                    "check": {
                        "type": "boolean",
                        "description": "Run `parts check` before & after mutation and return proof & mass deltas (default: false)."
                    },
                    "cal": {
                        "type": "string",
                        "description": "Optional calibration TOML profile used when `check: true`."
                    }
                },
                "required": ["file"],
                "additionalProperties": false
            }
        }
    ]);
    let list = tools.as_array_mut().unwrap();
    for (name, verb) in SCHEMA_TOOLS {
        let spec = crate::cli::schema::v4_command(verb).unwrap();
        let mut properties =
            json!({"file":{"type":"string","description":"Design path or sample alias"}});
        let required = if verb == "frontiers-verify" {
            properties = json!({});
            vec![]
        } else {
            vec!["file"]
        };
        if verb == "clone" {
            properties["file"]["description"] =
                json!("PLY or XYZ path, demo-broken-gear or demo-broken-bracket");
        }
        if verb == "scan-diff" {
            properties["scan"] = json!({"type":"string","description":"PLY, STL or XYZ path, required unless synthetic is true"});
        }
        for &(flag, description) in spec.flags {
            let key = flag.trim_start_matches('-').replace('-', "_");
            properties[&key] = match key.as_str() {
                "chemistry" => {
                    json!({"type":"string","enum":["nmc811","lfp","nca","lipo"],"description":"Cell chemistry"})
                }
                "cycles" | "samples" => {
                    json!({"type":"integer","minimum":1,"description":description})
                }
                "qty" => {
                    json!({"oneOf":[{"type":"array","items":{"type":"integer","minimum":1}},{"type":"string"}],"description":"Batch sizes"})
                }
                _ if crate::cli::schema::is_continuum(verb) && description.contains('|') => {
                    json!({"type":"string","enum":description.split('|').collect::<Vec<_>>()})
                }
                _ => json!({"type":v4_type(&key),"description":description}),
            };
        }
        list.push(json!({"name":name,"description":spec.summary,"inputSchema":{
            "type":"object","properties":properties,"required":required,"additionalProperties":false
        }}));
    }
    for (name, description) in [
        (
            "parts_hand_status",
            "Inspect Holos hand tracking and verify local model files without enabling the camera.",
        ),
        (
            "parts_xr_status",
            "Inspect connected Holos glasses, wear state and relative pose.",
        ),
    ] {
        list.push(json!({"name":name,"description":description,"inputSchema":{
            "type":"object","properties":{},"additionalProperties":false
        }}));
    }
    tools
}

const SCHEMA_TOOLS: [(&str, &str); 33] = [
    ("parts_mold", "mold"),
    ("parts_scan_diff", "scan-diff"),
    ("parts_circuit", "circuit"),
    ("parts_sim", "sim"),
    ("parts_factory", "factory"),
    ("parts_pr_pack", "pr-pack"),
    ("parts_em", "em"),
    ("parts_mpm", "mpm"),
    ("parts_multiphase", "multiphase"),
    ("parts_battery", "battery"),
    ("parts_iga", "iga"),
    ("parts_compressible", "compressible"),
    ("parts_durability", "durability"),
    ("parts_train_surrogate", "train-surrogate"),
    ("parts_comply", "comply"),
    ("parts_feel", "feel"),
    ("parts_ergo", "ergo"),
    ("parts_env", "env"),
    ("parts_pack", "pack"),
    ("parts_metal_fab", "metal-fab"),
    ("parts_linkage", "linkage"),
    ("parts_repair", "repair"),
    ("parts_lca", "lca"),
    ("parts_clone", "clone"),
    ("parts_buckle", "buckle"),
    ("parts_dem", "dem"),
    ("parts_tribology", "tribology"),
    ("parts_vibe", "vibe"),
    ("parts_rad", "rad"),
    ("parts_mag", "mag"),
    ("parts_wave_optics", "wave-optics"),
    ("parts_plasma", "plasma"),
    ("parts_frontiers_verify", "frontiers-verify"),
];
fn v4_type(key: &str) -> &'static str {
    match key {
        "temp_c" | "uv_hours" | "drop_mm" | "recycled_pct" | "distance_km" | "min_draft"
        | "tol" | "capacity_mah" | "current_a" | "duration" => "number",
        "reinforce" | "synthetic" | "qi" | "slosh" | "ip67" | "ip68" => "boolean",
        "cycles" | "samples" | "mli_layers" => "integer",
        "rpm" | "gravity" | "slip" | "hours" | "q" | "duration_s" | "srs_g" | "beta_deg"
        | "internal_w" | "ampere_turns" | "air_gap_mm" | "freq_hz" | "wavelength_nm"
        | "aperture_mm" | "focal_mm" | "laser_w" | "accel_v" | "altitude_km" => "number",
        "freq_ghz" | "seam_mm" | "drop_m" | "depth_m" | "heat_w" | "barrier_mm" | "load_n"
        | "mach" | "area_ratio" | "chamber_bar" | "years" | "rh_pct" => "number",
        _ => "string",
    }
}

fn call_v4(verb: &str, args: &Map<String, Value>) -> Result<Value, Value> {
    let spec = crate::cli::schema::v4_command(verb).unwrap();
    let mut tail = if verb == "frontiers-verify" {
        vec![]
    } else {
        vec![require_str(args, "file")?]
    };
    if verb == "scan-diff"
        && let Some(scan) = optional_str(args, "scan")?
    {
        tail.push(scan)
    }
    for (key, value) in args {
        if (key == "file" && verb != "frontiers-verify") || (key == "scan" && verb == "scan-diff") {
            continue;
        }
        let flag = format!("--{}", key.replace('_', "-"));
        if key.contains('-') || !spec.flags.iter().any(|(f, _)| *f == flag) {
            return Err(err_json(format!("unknown argument {key}")));
        }
        let raw = match (v4_type(key), value) {
            ("boolean", Value::Bool(b)) => {
                if *b {
                    tail.push(flag)
                }
                continue;
            }
            ("integer", Value::Number(n)) if n.is_u64() => n.to_string(),
            ("number", Value::Number(n)) => n.to_string(),
            ("string", Value::String(s)) => s.clone(),
            (_, Value::Array(a)) if key == "qty" => {
                a.iter().map(Value::to_string).collect::<Vec<_>>().join(",")
            }
            _ => return Err(err_json(format!("invalid type for {key}"))),
        };
        tail.push(format!("{flag}={raw}"));
    }
    crate::cli::v4_payload(spec, &tail).map_err(err_json)
}

fn handle_tools_call(id: Value, params: Option<&Value>) -> String {
    let Some(p) = params.and_then(Value::as_object) else {
        return jsonrpc_error(id, -32602, "Invalid params: expected object".into());
    };
    let Some(name) = p.get("name").and_then(Value::as_str) else {
        return jsonrpc_error(id, -32602, "Invalid params: missing tool name".into());
    };
    let empty_map = Map::new();
    let args = match p.get("arguments") {
        None | Some(Value::Null) => &empty_map,
        Some(Value::Object(map)) => map,
        Some(_) => {
            return jsonrpc_error(
                id,
                -32602,
                "Invalid params: `arguments` must be a JSON object".into(),
            );
        }
    };

    let tool_outcome = match name {
        "parts_check" => call_parts_check(args),
        "parts_inspect" => call_parts_inspect(args),
        "parts_render" => call_parts_render(args),
        "parts_diff" => call_parts_diff(args),
        "parts_notes" => call_parts_notes(args),
        "parts_try" => call_parts_try(args),
        "parts_cnc" => call_parts_cnc(args),
        "parts_unfold" => call_parts_unfold(args),
        "parts_optimize" => call_parts_optimize(args),
        "parts_multiphysics" => call_parts_multiphysics(args),
        "parts_measure" => call_parts_measure(args),
        "parts_drawing" => call_parts_drawing(args),
        "parts_cam" => call_parts_cam(args),
        "parts_solve" => call_parts_solve(args),
        "parts_decompile" => call_parts_decompile(args),
        "parts_board" => call_parts_board(args),
        "parts_review" => call_parts_review(args),
        "parts_set" => call_parts_set(args),
        "parts_hand_status" | "parts_xr_status" => {
            if !args.is_empty() {
                return jsonrpc_error(id, -32602, "Status tools take no arguments".into());
            }
            Ok(crate::cli::hand_xr::status(name == "parts_hand_status"))
        }
        other => {
            let Some((_, verb)) = SCHEMA_TOOLS.iter().find(|(name, _)| *name == other) else {
                return jsonrpc_error(id, -32602, format!("Unknown tool: {other}"));
            };
            call_v4(verb, args)
        }
    };

    let (payload, is_error) = match tool_outcome {
        Ok(val) => (val, false),
        Err(err_val) => (err_val, true),
    };
    let text = serde_json::to_string_pretty(&payload).unwrap_or_else(|_| payload.to_string());
    jsonrpc_ok(
        id,
        json!({
            "content": [
                {
                    "type": "text",
                    "text": text
                }
            ],
            "isError": is_error
        }),
    )
}

// ============================================================================
// Five MCP Tool Implementations
// ============================================================================

fn call_parts_check(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let strict = optional_bool(args, "strict")?.unwrap_or(false);
    let cal_path = optional_str(args, "cal")?;
    let overrides = parse_params_map(args.get("params"))?;

    let loaded = load_model(&file, &overrides).map_err(err_json)?;
    let mut effective = loaded.doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }

    let cal = match cal_path.as_deref() {
        Some(p) => parts_proof::load_calibration(Path::new(p)).map_err(err_json)?,
        None => parts_proof::default_calibration(),
    };
    let report = parts_proof::evaluate(&loaded.doc, &loaded.mesh, &effective, &cal);
    let strict_passed =
        report.passed && report.fail_count == 0 && (!strict || report.warn_count == 0);

    Ok(json!({
        "file": file,
        "strict": strict,
        "cal": cal_path,
        "passed": strict_passed,
        "exit_code": if strict_passed { 0 } else { 1 },
        "total_mass_g": loaded.mesh.total_mass_g,
        "report": report,
    }))
}

fn call_parts_inspect(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let face_query = optional_str(args, "face")?;
    let want_features = optional_bool(args, "features")?.unwrap_or(false);
    let overrides = parse_params_map(args.get("params"))?;

    let loaded = load_model(&file, &overrides).map_err(err_json)?;
    let is_external_step = matches!(&loaded.doc.model_kind, ModelKind::External(p)
        if p.extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp")));
    let recognized_features = (want_features || is_external_step)
        .then(|| parts_geom::inspect_step_features(&loaded.mesh));

    if let Some(query) = face_query {
        let found = loaded
            .mesh
            .face_by_path(&query)
            .or_else(|| loaded.mesh.faces.iter().find(|f| f.path.contains(&query)));
        let Some(face) = found else {
            let available: Vec<&str> = loaded.mesh.faces.iter().map(|f| f.path.as_str()).collect();
            return Err(json!({
                "code": "#REF!",
                "error": format!("face '{query}' not found in {}", loaded.doc.title),
                "available_faces": available,
            }));
        };
        return Ok(json!({
            "file": file,
            "title": loaded.doc.title,
            "face": face,
        }));
    }

    let sz = loaded.mesh.bounds.size();
    let bores: Vec<Value> = loaded
        .mesh
        .faces
        .iter()
        .filter_map(|f| match f.kind {
            SurfaceKind::Cylinder { radius, axis } => Some(json!({
                "face_id": f.face_id,
                "path": f.path,
                "part_name": f.part_name,
                "diameter_mm": radius * 2.0,
                "radius_mm": radius,
                "axis": [axis.x, axis.y, axis.z],
                "centroid_mm": [f.centroid.x, f.centroid.y, f.centroid.z],
                "area_mm2": f.area_mm2,
                "overhang_deg": f.overhang_deg,
                "is_bought": f.is_bought,
            })),
            _ => None,
        })
        .collect();

    Ok(json!({
        "file": file,
        "name": loaded.mesh.name,
        "title": loaded.doc.title,
        "watertight": loaded.mesh.watertight,
        "total_mass_g": loaded.mesh.total_mass_g,
        "bounds_mm": [sz.x, sz.y, sz.z],
        "bounds_min_mm": [loaded.mesh.bounds.min.x, loaded.mesh.bounds.min.y, loaded.mesh.bounds.min.z],
        "bounds_max_mm": [loaded.mesh.bounds.max.x, loaded.mesh.bounds.max.y, loaded.mesh.bounds.max.z],
        "part_count": loaded.mesh.parts.len(),
        "face_count": loaded.mesh.faces.len(),
        "params": loaded.doc.params,
        "parts": loaded.mesh.parts,
        "bores": bores,
        "faces": loaded.mesh.faces,
        "recognized_features": recognized_features,
    }))
}

fn call_parts_render(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let views_str = optional_str(args, "views")?.unwrap_or_else(|| "iso".into());
    let dfm = optional_bool(args, "dfm")?.unwrap_or(false);
    let changes = optional_bool(args, "changes")?.unwrap_or(false);
    let fea = optional_bool(args, "fea")?.unwrap_or(false);
    let thermal = optional_bool(args, "thermal")?.unwrap_or(false);
    let flow = optional_bool(args, "flow")?.unwrap_or(false);
    let modal = optional_bool(args, "modal")?.unwrap_or(false);
    let topo = optional_bool(args, "topo")?.unwrap_or(false)
        || optional_bool(args, "optimize")?.unwrap_or(false);
    let cam_sim = optional_f32(args, "cam_sim")?.map(|v| v.clamp(0.0, 1.0));
    let latch_deg = optional_f32(args, "latch")?
        .unwrap_or(0.0)
        .clamp(0.0, 115.0);
    let section_str = optional_str(args, "section")?.unwrap_or_else(|| "none".into());
    let explode = optional_f32(args, "explode")?
        .unwrap_or(0.0)
        .clamp(0.0, 2.0);
    let theme_str = optional_str(args, "theme")?.unwrap_or_else(|| "graphite".into());
    let out_opt = optional_str(args, "out")?;
    let overrides = parse_params_map(args.get("params"))?;

    let (quad, preset) = match views_str.to_ascii_lowercase().as_str() {
        "quad" => (true, ViewPreset::Iso),
        "iso" => (false, ViewPreset::Iso),
        "front" => (false, ViewPreset::Front),
        "right" => (false, ViewPreset::Right),
        "top" => (false, ViewPreset::Top),
        other => {
            return Err(err_json(format!(
                "unknown views '{other}' (expected iso|front|right|top|quad)"
            )));
        }
    };

    let section_axis = match section_str.to_ascii_lowercase().as_str() {
        "none" | "off" => SectionAxis::None,
        "x" => SectionAxis::X,
        "y" => SectionAxis::Y,
        "z" => SectionAxis::Z,
        other => {
            return Err(err_json(format!(
                "unknown section '{other}' (expected none|x|y|z)"
            )));
        }
    };

    let theme = ThemePreset::from_str_name(&theme_str).ok_or_else(|| {
        err_json(format!(
            "unknown theme '{theme_str}' (expected omarchy|graphite|gruvbox|latte|rose-pine)"
        ))
    })?;

    let mode = if cam_sim.is_some() {
        RenderMode::CamStock
    } else if topo {
        RenderMode::TopoDensity
    } else if thermal {
        RenderMode::Thermal
    } else if flow {
        RenderMode::FlowVelocity
    } else if modal {
        RenderMode::ModalMode
    } else if fea {
        RenderMode::FeaStress
    } else if changes {
        RenderMode::SpatialDiff
    } else if dfm {
        RenderMode::DfmOverhang
    } else {
        RenderMode::Shaded
    };

    let loaded = load_model_at(&file, &overrides, latch_deg).map_err(err_json)?;
    let mut effective = loaded.doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }
    let (render_mesh, stress_values, cam_preview, fea_meta) = if mode == RenderMode::CamStock {
        let bundle = multiphysics::run_cam_suite(&loaded.doc, &loaded.mesh, None);
        let overlay =
            multiphysics::build_cam_preview_overlay(&bundle.program, cam_sim.unwrap_or(0.65));
        (loaded.mesh, None, Some(Arc::new(overlay)), None)
    } else if mode == RenderMode::TopoDensity {
        let rep = parts_sim::optimize_part_for_doc(
            &loaded.doc,
            &loaded.mesh,
            0.45,
            MfgFilter::PrintOverhang {
                max_angle_deg: 45.0,
            },
        );
        let field = multiphysics::project_topo_density_to_field(&rep, &loaded.mesh);
        let sv = Some(Arc::new(field.vertex_stress_01));
        (loaded.mesh, sv, None, None)
    } else if mode == RenderMode::Thermal {
        let bundle = multiphysics::run_thermal_and_cfd(&loaded.doc, &loaded.mesh, &effective);
        let sv = Some(Arc::new(bundle.cht.thermal_field.vertex_stress_01.clone()));
        (loaded.mesh, sv, None, None)
    } else if mode == RenderMode::FlowVelocity {
        let bundle = multiphysics::run_thermal_and_cfd(&loaded.doc, &loaded.mesh, &effective);
        let sv = Some(Arc::new(bundle.cfd.velocity_field.vertex_stress_01.clone()));
        (loaded.mesh, sv, None, None)
    } else if mode == RenderMode::ModalMode {
        let rep = multiphysics::run_modal(&loaded.doc, &loaded.mesh);
        let sv = Some(Arc::new(rep.mode_field.vertex_stress_01.clone()));
        (loaded.mesh, sv, None, None)
    } else if mode == RenderMode::FeaStress {
        let fea_cfg = FeaConfig {
            material: FilamentKind::from_material_str(&loaded.doc.material),
            ..FeaConfig::default()
        };
        let res = parts_sim::solve_h8_mesh_fea(&loaded.doc, &loaded.mesh, &fea_cfg);
        let sv = Some(Arc::new(res.stress_field.vertex_stress_01.clone()));
        let meta = Some(fea_summary_json(&res));
        (loaded.mesh, sv, None, meta)
    } else if changes && !overrides.is_empty() {
        let base = load_model_at(&file, &BTreeMap::new(), latch_deg).map_err(err_json)?;
        let report = parts_geom::compute_spatial_diff(&loaded.mesh, &base.mesh);
        (report.diff_mesh, None, None, None)
    } else {
        (loaded.mesh, None, None, None)
    };

    let pal = theme.resolve();
    let (bg, grid, edge, accent) = pal.to_viewport_colors();
    let opts = HeadlessRenderOpts {
        width: 1200,
        height: 840,
        quad,
        preset,
        mode,
        explode,
        section_axis,
        bg_color: bg,
        grid_color: grid,
        edge_color: edge,
        accent_color: accent,
        stress_values,
        cam_preview,
        ..HeadlessRenderOpts::default()
    };

    let png = parts_view::render_mesh_png(&render_mesh, &opts).map_err(err_json)?;
    let out_path = out_opt.map(PathBuf::from).unwrap_or_else(|| {
        let stem = Path::new(&file)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("model");
        std::env::temp_dir().join(format!("parts_mcp_{stem}_{views_str}.png"))
    });
    write_output_file(&out_path, &png).map_err(err_json)?;

    let mode_label = match mode {
        RenderMode::Shaded => "shaded",
        RenderMode::DfmOverhang => "dfm",
        RenderMode::SpatialDiff => "changes",
        RenderMode::FeaStress => "fea",
        RenderMode::Thermal => "thermal",
        RenderMode::FlowVelocity => "flow",
        RenderMode::ModalMode => "modal",
        RenderMode::TopoDensity => "topo",
        RenderMode::CamStock => "cam",
        RenderMode::MetrologyDev => "metrology-sim",
        RenderMode::MoldFill => "mold-fill",
        RenderMode::OpticsRf => "optics-rf",
        RenderMode::EmField => "em-field",
        RenderMode::MpmDamage => "mpm-damage",
        RenderMode::MultiphaseSeal => "multiphase",
        RenderMode::BatteryThermal => "battery-thermal",
        RenderMode::CompressibleMach => "mach",
        RenderMode::DurabilityRisk => "durability",
        RenderMode::SafetyCompliance => "compliance",
        RenderMode::EnvCorrosion => "corrosion",
        RenderMode::MetalFabRisk => "metal-fab",
        RenderMode::BuckleWhirl => "buckle",
        RenderMode::TribologyContact => "tribology",
        RenderMode::OrbitalRadiation => "radiation",
        RenderMode::MagneticPlasma => "magneto",
    };

    Ok(json!({
        "file": file,
        "out": out_path.display().to_string(),
        "width": opts.width,
        "height": opts.height,
        "bytes": png.len(),
        "views": views_str,
        "mode": mode_label,
        "fea": fea_meta,
        "section": section_str,
        "explode": explode,
        "theme": theme.label(),
    }))
}

fn call_parts_diff(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let against = optional_str(args, "against")?;
    let overrides = parse_params_map(args.get("params"))?;
    let out_opt = optional_str(args, "out")?;

    let current = load_model(&file, &overrides).map_err(err_json)?;
    let (baseline_label, baseline_mesh) = match against.as_deref() {
        Some(target) if target.eq_ignore_ascii_case("HEAD") => {
            let disk_path = resolve_model_disk_path(&file).ok_or_else(|| {
                err_json(format!(
                    "--against HEAD requires a file on disk (could not find '{file}')"
                ))
            })?;
            load_git_head_mesh(&disk_path).map_err(err_json)?
        }
        Some(base_file) => {
            let base = load_model(base_file, &BTreeMap::new()).map_err(err_json)?;
            (base_file.to_string(), base.mesh)
        }
        None => {
            let base = load_model(&file, &BTreeMap::new()).map_err(err_json)?;
            (format!("{file} (defaults)"), base.mesh)
        }
    };

    let report = parts_geom::compute_spatial_diff(&current.mesh, &baseline_mesh);

    let rendered_out = if let Some(out_str) = out_opt {
        let pal = ThemePreset::Graphite.resolve();
        let (bg, grid, edge, accent) = pal.to_viewport_colors();
        let opts = HeadlessRenderOpts {
            width: 1200,
            height: 840,
            quad: false,
            preset: ViewPreset::Iso,
            mode: RenderMode::SpatialDiff,
            bg_color: bg,
            grid_color: grid,
            edge_color: edge,
            accent_color: accent,
            ..HeadlessRenderOpts::default()
        };
        let png = parts_view::render_mesh_png(&report.diff_mesh, &opts).map_err(err_json)?;
        let out_path = PathBuf::from(&out_str);
        write_output_file(&out_path, &png).map_err(err_json)?;
        Some(out_path.display().to_string())
    } else {
        None
    };

    let unchanged_count = report
        .diff_mesh
        .faces
        .iter()
        .filter(|f| f.diff == parts_geom::DiffTag::Unchanged)
        .count();
    let changed = !report.added_faces.is_empty()
        || !report.removed_faces.is_empty()
        || !report.shifted_faces.is_empty()
        || !report.bore_drifts.is_empty()
        || report.volume_delta_mm3.abs() > 0.1;

    Ok(json!({
        "file": file,
        "against": against,
        "baseline": baseline_label,
        "out": rendered_out,
        "volumetric_iou": report.volumetric_iou,
        "volume_delta_mm3": report.volume_delta_mm3,
        "bbox_delta_mm": report.bbox_delta_mm,
        "added_faces": report.added_faces,
        "removed_faces": report.removed_faces,
        "shifted_faces": report.shifted_faces,
        "bore_drifts": report.bore_drifts,
        "diff": {
            "changed": changed,
            "volumetric_iou": report.volumetric_iou,
            "volume_delta_mm3": report.volume_delta_mm3,
            "bbox_delta_mm": report.bbox_delta_mm,
            "counts": {
                "added": report.added_faces.len(),
                "removed": report.removed_faces.len(),
                "shifted": report.shifted_faces.len(),
                "unchanged": unchanged_count,
            },
            "added_faces": report.added_faces,
            "removed_faces": report.removed_faces,
            "shifted_faces": report.shifted_faces,
            "bore_drifts": report.bore_drifts,
        },
    }))
}

fn call_parts_notes(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let action = optional_str(args, "action")?.unwrap_or_else(|| "list".into());

    let mut loaded = load_model(&file, &BTreeMap::new()).map_err(err_json)?;

    match action.to_ascii_lowercase().as_str() {
        "list" => {
            let open_count = loaded.sidecar.pins.iter().filter(|p| !p.resolved).count();
            Ok(json!({
                "file": file,
                "title": loaded.doc.title,
                "count": loaded.sidecar.pins.len(),
                "open_count": open_count,
                "pins": loaded.sidecar.pins,
            }))
        }
        "add" => {
            let face = require_str(args, "face")?;
            let text = require_str(args, "text")?;
            let author = optional_str(args, "author")?.unwrap_or_else(|| "agent".into());

            if face.trim().is_empty() {
                return Err(err_json("face must not be empty".into()));
            }
            if text.trim().is_empty() {
                return Err(err_json("text must not be empty".into()));
            }
            if loaded.mesh.face_by_path(&face).is_none() {
                let available: Vec<&str> =
                    loaded.mesh.faces.iter().map(|f| f.path.as_str()).collect();
                return Err(json!({
                    "code": "#REF!",
                    "error": format!("face '{face}' not found in {}", loaded.doc.title),
                    "available_faces": available,
                }));
            }

            let existing_ids: HashSet<String> =
                loaded.sidecar.pins.iter().map(|p| p.id.clone()).collect();
            let mut next_num = loaded.sidecar.pins.len() + 1;
            let mut pin_id = format!("pin-{next_num}");
            while existing_ids.contains(&pin_id) {
                next_num += 1;
                pin_id = format!("pin-{next_num}");
            }

            let pin = ReviewPin {
                id: pin_id,
                face,
                author,
                text,
                resolved: false,
            };
            loaded.sidecar.pins.push(pin.clone());

            let (persisted, sidecar_path) = if let Some(ref model_path) = loaded.doc.source_path {
                parts_lang::save_sidecar(model_path, &loaded.sidecar).map_err(err_json)?;
                (
                    true,
                    Some(model_path.with_extension("view.toml").display().to_string()),
                )
            } else {
                (false, None)
            };

            Ok(json!({
                "file": file,
                "action": "add",
                "pin": pin,
                "persisted": persisted,
                "sidecar_path": sidecar_path,
                "total_pins": loaded.sidecar.pins.len(),
            }))
        }
        other => Err(err_json(format!(
            "unknown notes action '{other}' (expected list|add)"
        ))),
    }
}

fn call_parts_try(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let load_n_opt = optional_f32(args, "load_n")?.map(|n| n.max(0.1));
    let latch_deg = optional_f32(args, "latch_deg")?
        .unwrap_or(0.0)
        .clamp(0.0, 115.0);
    let creep_hours = optional_f32(args, "creep_hours")?.unwrap_or(0.0).max(0.0);
    let mat_opt = optional_str(args, "material")?;
    let orient_str = optional_str(args, "orientation")?.unwrap_or_else(|| "upright".into());
    let infill_opt = optional_f32(args, "infill")?;
    let walls_opt = args
        .get("walls")
        .and_then(Value::as_u64)
        .map(|w| w.clamp(1, 20) as u32);
    let out_opt = optional_str(args, "out")?;
    let overrides = parse_params_map(args.get("params"))?;

    let orientation = parse_print_orientation(&orient_str).map_err(err_json)?;
    let loaded = load_model_at(&file, &overrides, latch_deg).map_err(err_json)?;
    let load_n = load_n_opt.unwrap_or_else(|| {
        parts_proof::extract_must_hold_rules(&loaded.doc)
            .first()
            .map(|r| r.force_n)
            .unwrap_or(35.0)
    });

    let mut effective = loaded.doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }

    let sim_inputs = SimInputs {
        load_n,
        latch_angle_deg: latch_deg,
        ..SimInputs::default()
    };
    let try_it = parts_sim::run_try_it_suite(&loaded.doc, &loaded.mesh, &effective, &sim_inputs);

    let material = match mat_opt {
        Some(m) => parse_filament_kind(&m).map_err(err_json)?,
        None => FilamentKind::from_material_str(&loaded.doc.material),
    };
    let base_cfg = FeaConfig {
        material,
        orientation: match orientation {
            OrientationArg::Single(o) => o,
            OrientationArg::Compare => PrintOrientation::UprightZ,
        },
        wall_loops: walls_opt.unwrap_or(FeaConfig::default().wall_loops),
        infill_density: infill_opt
            .map(|d| d.clamp(0.0, 1.0))
            .unwrap_or(FeaConfig::default().infill_density),
        creep_hours,
        load_n,
        ..FeaConfig::default()
    };

    let (fea, comparisons) = match orientation {
        OrientationArg::Single(_) => (
            parts_sim::solve_h8_mesh_fea(&loaded.doc, &loaded.mesh, &base_cfg),
            None,
        ),
        OrientationArg::Compare => {
            let results = parts_sim::compare_orientations_fea(&loaded.doc, &loaded.mesh, &base_cfg);
            let best = results
                .iter()
                .max_by(|a, b| {
                    a.safety_factor_xy
                        .min(a.safety_factor_z)
                        .total_cmp(&b.safety_factor_xy.min(b.safety_factor_z))
                })
                .cloned()
                .unwrap_or_else(|| {
                    parts_sim::solve_h8_mesh_fea(&loaded.doc, &loaded.mesh, &base_cfg)
                });
            (best, Some(results))
        }
    };

    let (rendered_out, rendered_bytes) = if let Some(out_str) = out_opt {
        let pal = ThemePreset::Graphite.resolve();
        let (bg, grid, edge, accent) = pal.to_viewport_colors();
        let opts = HeadlessRenderOpts {
            width: 1200,
            height: 840,
            quad: false,
            preset: ViewPreset::Iso,
            mode: RenderMode::FeaStress,
            bg_color: bg,
            grid_color: grid,
            edge_color: edge,
            accent_color: accent,
            stress_values: Some(Arc::new(fea.stress_field.vertex_stress_01.clone())),
            ..HeadlessRenderOpts::default()
        };
        let png = parts_view::render_mesh_png(&loaded.mesh, &opts).map_err(err_json)?;
        let out_path = PathBuf::from(&out_str);
        write_output_file(&out_path, &png).map_err(err_json)?;
        (Some(out_path.display().to_string()), Some(png.len()))
    } else {
        (None, None)
    };

    let xpbd_passed = try_it.passed;
    let fea_passed = match &comparisons {
        Some(list) => list.iter().any(|r| r.passed),
        None => fea.passed,
    };
    let passed = xpbd_passed && fea_passed;

    Ok(json!({
        "file": file,
        "title": loaded.doc.title,
        "passed": passed,
        "xpbd_passed": xpbd_passed,
        "fea_passed": fea_passed,
        "provenance": FEA_PROVENANCE_NOTE,
        "try_it": try_it,
        "fea": fea_summary_json(&fea),
        "orientation_comparison": comparisons
            .as_ref()
            .map(|list| list.iter().map(fea_summary_json).collect::<Vec<_>>()),
        "out": rendered_out,
        "bytes": rendered_bytes,
    }))
}

fn call_parts_cnc(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let mode_opt = optional_str(args, "mode")?;
    let material_str = optional_str(args, "material")?.unwrap_or_else(|| "al6061".into());
    let tool_d = optional_f32(args, "tool_d")?.unwrap_or(3.0).max(0.25);
    let overrides = parse_params_map(args.get("params"))?;

    let material = parse_cnc_material(&material_str).map_err(err_json)?;
    let mut fits: Vec<(String, f64, String)> = Vec::new();
    if let Some(arr) = args.get("fits").and_then(Value::as_array) {
        for item in arr {
            let Some(s) = item.as_str() else {
                return Err(err_json("each element of 'fits' must be a string".into()));
            };
            fits.push(parse_cnc_fit_arg(s).map_err(err_json)?);
        }
    }

    let loaded = load_model(&file, &overrides).map_err(err_json)?;
    if fits.is_empty() && matches!(loaded.doc.model_kind, ModelKind::ServoBracket) {
        fits.push(("cnc_base.bearing_bore".into(), 20.0, "H7/g6".into()));
    }
    let mode = match mode_opt {
        Some(m) => parse_cnc_mode(&m).map_err(err_json)?,
        None if matches!(loaded.doc.model_kind, ModelKind::ServoBracket) => {
            CncMachineMode::Indexed3Plus2
        }
        None => CncMachineMode::ThreeAxisTop,
    };

    let cfg = CncDfmConfig {
        mode,
        material,
        min_tool_diameter_mm: tool_d,
        max_pocket_ld_ratio: 6.0,
        iso286_fits: fits,
    };
    let report = parts_proof::evaluate_cnc_dfm(&loaded.doc, &loaded.mesh, &cfg);

    Ok(json!({
        "file": file,
        "title": loaded.doc.title,
        "passed": report.passed,
        "mode": report.mode.as_str(),
        "material": material.as_str(),
        "min_tool_diameter_mm": tool_d,
        "recommended_setups": report.recommended_setups,
        "accessible_face_pct": report.accessible_face_pct,
        "undercut_faces": report.undercut_faces,
        "min_internal_radius_mm": report.min_internal_radius_mm,
        "max_pocket_ld_ratio": report.max_pocket_ld_ratio,
        "min_wall_mm": report.min_wall_mm,
        "iso286_results": report.iso286_results,
        "findings": report.findings,
        "checks": report.checks,
    }))
}

fn call_parts_unfold(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let mat_opt = optional_str(args, "material")?;
    let thickness_opt = optional_f32(args, "thickness")?.map(f64::from);
    let k_opt = optional_f32(args, "k_factor")?.map(f64::from);
    let fmt = optional_str(args, "format")?.unwrap_or_else(|| "both".into());
    let out_opt = optional_str(args, "out")?;
    let overrides = parse_params_map(args.get("params"))?;

    let loaded = load_model(&file, &overrides).map_err(err_json)?;
    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");

    let mut effective = loaded.doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }
    let mut spec = crate::state::sheet_spec_for_doc(&loaded.doc, stem, &loaded.mesh, &effective);
    if let Some(m_str) = mat_opt {
        spec.material = parse_sheet_material(&m_str).map_err(err_json)?;
    }
    if let Some(t) = thickness_opt {
        spec.thickness_mm = t.max(0.2);
    }
    if let Some(k) = k_opt {
        spec.k_factor_override = Some(k.clamp(0.1, 0.9));
    }

    let report = parts_fab::unfold_sheet_metal(&spec);
    let (dxf_path, pdf_path) = match fmt.to_ascii_lowercase().as_str() {
        "dxf" => {
            let p = out_opt.map(PathBuf::from).unwrap_or_else(|| {
                std::env::temp_dir().join(format!("parts_mcp_unfold_{stem}.dxf"))
            });
            parts_fab::write_flat_pattern_dxf(&report, &p).map_err(err_json)?;
            (Some(p.display().to_string()), None)
        }
        "pdf" => {
            let p = out_opt.map(PathBuf::from).unwrap_or_else(|| {
                std::env::temp_dir().join(format!("parts_mcp_unfold_{stem}_1to1.pdf"))
            });
            parts_fab::write_cut_template_pdf(&report, &p).map_err(err_json)?;
            (None, Some(p.display().to_string()))
        }
        "both" => {
            let (dp, pp) = match out_opt.map(PathBuf::from) {
                Some(ref base) if base.is_dir() => (
                    base.join(format!("{stem}-flat.dxf")),
                    base.join(format!("{stem}-cut-1to1.pdf")),
                ),
                Some(ref base) => (base.with_extension("dxf"), base.with_extension("pdf")),
                None => (
                    std::env::temp_dir().join(format!("parts_mcp_unfold_{stem}.dxf")),
                    std::env::temp_dir().join(format!("parts_mcp_unfold_{stem}_1to1.pdf")),
                ),
            };
            parts_fab::write_flat_pattern_dxf(&report, &dp).map_err(err_json)?;
            parts_fab::write_cut_template_pdf(&report, &pp).map_err(err_json)?;
            (
                Some(dp.display().to_string()),
                Some(pp.display().to_string()),
            )
        }
        other => {
            return Err(err_json(format!(
                "unknown format '{other}' (expected dxf|pdf|both)"
            )));
        }
    };

    Ok(json!({
        "file": file,
        "title": loaded.doc.title,
        "dfm_passed": report.dfm_passed,
        "material": report.material.name(),
        "thickness_mm": report.thickness_mm,
        "k_factor": report.k_factor,
        "flat_width_mm": report.flat_width_mm,
        "flat_length_mm": report.flat_length_mm,
        "flat_area_mm2": report.flat_area_mm2,
        "mass_g": report.mass_g,
        "bend_lines": report.bend_lines,
        "holes": report.holes,
        "dfm_findings": report.findings,
        "dxf_path": dxf_path,
        "pdf_path": pdf_path,
    }))
}

fn call_parts_optimize(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let vol_frac = optional_f32(args, "vol_frac")?
        .map(f64::from)
        .unwrap_or(0.45)
        .clamp(0.15, 0.90);
    let mfg_str = optional_str(args, "mfg_filter")?.unwrap_or_else(|| "overhang".into());
    let overhang_deg = optional_f32(args, "overhang_deg")?
        .map(f64::from)
        .unwrap_or(45.0)
        .clamp(15.0, 80.0);
    let overrides = parse_params_map(args.get("params"))?;

    let mfg_filter = match mfg_str.to_ascii_lowercase().as_str() {
        "overhang" | "print" => MfgFilter::PrintOverhang {
            max_angle_deg: overhang_deg,
        },
        "cnc-3axis" | "cnc" | "3axis" => MfgFilter::CncThreeAxisTop,
        "free" | "none" => MfgFilter::None,
        other => {
            return Err(err_json(format!(
                "unknown mfg_filter '{other}' (expected overhang|cnc-3axis|free)"
            )));
        }
    };

    let loaded = load_model(&file, &overrides).map_err(err_json)?;
    let report = parts_sim::optimize_part_for_doc(&loaded.doc, &loaded.mesh, vol_frac, mfg_filter);

    Ok(json!({
        "file": file,
        "title": loaded.doc.title,
        "passed": report.passed,
        "mfg_filter": report.mfg_filter_name,
        "nx": report.nx,
        "ny": report.ny,
        "nz": report.nz,
        "iterations": report.iterations,
        "initial_compliance": report.initial_compliance,
        "final_compliance": report.final_compliance,
        "compliance_reduction_pct": report.compliance_reduction_pct,
        "target_vol_frac": vol_frac,
        "achieved_vol_frac": report.achieved_vol_frac,
        "overhang_violation_pct": report.overhang_violation_pct,
        "graded_infill_cells": report.graded_infill.len(),
        "recommended_rib_params": report.recommended_rib_params,
    }))
}

fn call_parts_multiphysics(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let load_n_opt = optional_f32(args, "load_n")?.map(|n| n.max(0.1));
    let mut want_gradients = optional_bool(args, "gradients")?.unwrap_or(false);
    let mut want_thermal = optional_bool(args, "thermal")?.unwrap_or(false);
    let mut want_cfd = optional_bool(args, "cfd")?.unwrap_or(false);
    let mut want_magnet = optional_bool(args, "magnet")?.unwrap_or(false);
    let mut want_modal = optional_bool(args, "modal")?.unwrap_or(false);
    let drop_m = optional_f32(args, "drop_m")?.map(f64::from);
    let mc_n = args
        .get("montecarlo_n")
        .and_then(Value::as_u64)
        .map(|n| (n as usize).clamp(100, 100_000));
    let want_toolpath = optional_bool(args, "toolpath_exact")?.unwrap_or(false);
    let want_nonlinear = optional_bool(args, "nonlinear")?.unwrap_or(false);
    let want_warp = optional_bool(args, "warp")?.unwrap_or(false);
    let overrides = parse_params_map(args.get("params"))?;

    // If caller invoked `parts_multiphysics` with only `file`, run core v2.0 suite automatically.
    let any_explicit = want_gradients
        || want_thermal
        || want_cfd
        || want_magnet
        || want_modal
        || drop_m.is_some()
        || mc_n.is_some()
        || want_toolpath
        || want_nonlinear
        || want_warp;
    if !any_explicit {
        want_gradients = true;
        want_thermal = true;
        want_cfd = true;
        want_magnet = true;
        want_modal = true;
    }

    let loaded = load_model(&file, &overrides).map_err(err_json)?;
    let mut effective = loaded.doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }
    let load_n = load_n_opt.unwrap_or_else(|| {
        parts_proof::extract_must_hold_rules(&loaded.doc)
            .first()
            .map(|r| r.force_n)
            .unwrap_or(35.0)
    });

    let mut all_passed = true;
    let gradients_val = if want_gradients {
        let g = multiphysics::run_gradients(&loaded.doc, &loaded.mesh, load_n);
        serde_json::to_value(&g).unwrap_or(Value::Null)
    } else {
        Value::Null
    };

    let thermal_cfd = if want_thermal || want_cfd {
        let tc = multiphysics::run_thermal_and_cfd(&loaded.doc, &loaded.mesh, &effective);
        all_passed &= tc.passed;
        Some(tc)
    } else {
        None
    };

    let magnet_val = if want_magnet {
        let m = multiphysics::run_magnetics(&loaded.doc, &effective);
        all_passed &= m.passed;
        serde_json::to_value(&m).unwrap_or(Value::Null)
    } else {
        Value::Null
    };

    let modal_val = if want_modal {
        let m = multiphysics::run_modal(&loaded.doc, &loaded.mesh);
        all_passed &= m.passed;
        json!({
            "fundamental_hz": m.fundamental_hz,
            "min_required_hz": m.min_required_hz,
            "frequencies_hz": m.frequencies_hz,
            "klipper_shaper": m.klipper_shaper,
            "klipper_shaper_freq_hz": m.klipper_shaper_freq_hz,
            "klipper_max_accel_mm_s2": m.klipper_max_accel_mm_s2,
            "passed": m.passed,
            "summary": m.summary,
        })
    } else {
        Value::Null
    };

    let drop_val = if let Some(h) = drop_m {
        let d = multiphysics::run_drop_test(&loaded.doc, &loaded.mesh, &effective, h);
        all_passed &= d.passed;
        serde_json::to_value(&d).unwrap_or(Value::Null)
    } else {
        Value::Null
    };

    let mc_val = if let Some(n) = mc_n {
        let cal = parts_proof::default_calibration();
        let mc = multiphysics::run_montecarlo(&loaded.doc, &effective, &cal, n);
        all_passed &= mc.passed;
        serde_json::to_value(&mc).unwrap_or(Value::Null)
    } else {
        Value::Null
    };

    let toolpath_val = if want_toolpath {
        let tp = multiphysics::run_toolpath_exact_fea(&loaded.doc, &loaded.mesh, load_n);
        all_passed &= tp.passed;
        json!({
            "sliced_layers": tp.sliced_layers,
            "exported_roads": tp.exported_roads,
            "exported_seams": tp.exported_seams,
            "xy_safety_factor": tp.result.xy_safety_factor,
            "z_safety_factor": tp.result.z_safety_factor,
            "seam_safety_factor": tp.result.seam_safety_factor,
            "peak_von_mises_mpa": tp.result.peak_von_mises_mpa,
            "peak_seam_stress_mpa": tp.result.peak_seam_stress_mpa,
            "seam_initiation_detected": tp.result.seam_initiation_detected,
            "passed": tp.passed,
            "provenance": tp.result.provenance,
        })
    } else {
        Value::Null
    };

    let nonlinear_val = if want_nonlinear {
        let nl = multiphysics::run_nonlinear_suite(&loaded.doc, &loaded.mesh, &effective, load_n);
        all_passed &= nl.passed;
        serde_json::to_value(&nl).unwrap_or(Value::Null)
    } else {
        Value::Null
    };

    let warp_val = if want_warp {
        let w = multiphysics::run_warpage(&loaded.doc, &loaded.mesh);
        json!({
            "material": w.material,
            "max_corner_lift_mm": w.max_corner_lift_mm,
            "bow_mm": w.bow_mm,
            "peak_peel_stress_mpa": w.peak_peel_stress_mpa,
            "bed_adhesion_mpa": w.bed_adhesion_mpa,
            "peel_risk_corners": w.peel_risk_corners.len(),
            "warp_passed": w.warp_passed,
            "summary": w.summary,
        })
    } else {
        Value::Null
    };

    let thermal_val = thermal_cfd.as_ref().map(|tc| {
        json!({
            "compute_backend": tc.compute_backend,
            "compute_adapter": tc.compute_adapter,
            "gpu_thermal_max_c": tc.gpu_thermal_max_c,
            "max_soc_c": tc.cht.max_soc_c,
            "max_wall_c": tc.cht.max_wall_c,
            "heatsink_base_c": tc.cht.heatsink_base_c,
            "fin_efficiency": tc.cht.fin_efficiency,
            "h_conv_w_m2k": tc.cht.h_conv_w_m2k,
            "passed": tc.cht.passed,
            "summary": tc.cht.summary,
        })
    });
    let cfd_val = thermal_cfd.as_ref().map(|tc| {
        json!({
            "compute_backend": tc.compute_backend,
            "gpu_lbm_max_speed_mps": tc.gpu_lbm_max_speed_mps,
            "mean_velocity_mps": tc.cfd.mean_velocity_mps,
            "max_velocity_mps": tc.cfd.max_velocity_mps,
            "pressure_drop_pa": tc.cfd.pressure_drop_pa,
            "reynolds_number": tc.cfd.reynolds_number,
            "converged": tc.cfd.converged,
            "summary": tc.cfd.summary,
        })
    });

    Ok(json!({
        "file": file,
        "title": loaded.doc.title,
        "passed": all_passed,
        "gradients": gradients_val,
        "thermal": thermal_val,
        "cfd": cfd_val,
        "magnet": magnet_val,
        "modal": modal_val,
        "drop": drop_val,
        "montecarlo": mc_val,
        "toolpath_exact": toolpath_val,
        "nonlinear": nonlinear_val,
        "warp": warp_val,
    }))
}

fn call_parts_measure(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let face_a = require_str(args, "face_a")?;
    let face_b = require_str(args, "face_b")?;
    let views_str = optional_str(args, "views")?.unwrap_or_else(|| "iso".into());
    let theme_str = optional_str(args, "theme")?.unwrap_or_else(|| "graphite".into());
    let out_opt = optional_str(args, "out")?;
    let overrides = parse_params_map(args.get("params"))?;

    let (quad, preset) = match views_str.to_ascii_lowercase().as_str() {
        "quad" => (true, ViewPreset::Iso),
        "iso" => (false, ViewPreset::Iso),
        "front" => (false, ViewPreset::Front),
        "right" => (false, ViewPreset::Right),
        "top" => (false, ViewPreset::Top),
        other => {
            return Err(err_json(format!(
                "unknown views '{other}' (expected iso|front|right|top|quad)"
            )));
        }
    };
    let theme = ThemePreset::from_str_name(&theme_str).ok_or_else(|| {
        err_json(format!(
            "unknown theme '{theme_str}' (expected omarchy|graphite|gruvbox|latte|rose-pine)"
        ))
    })?;

    let loaded = load_model(&file, &overrides).map_err(err_json)?;
    let m = parts_view::measure_face_paths(&loaded.mesh, &face_a, &face_b).map_err(|e| {
        json!({
            "code": "#REF!",
            "error": e,
        })
    })?;

    let (rendered_out, rendered_bytes) = if let Some(out_str) = out_opt {
        let pal = theme.resolve();
        let (bg, grid, edge, accent) = pal.to_viewport_colors();
        let opts = HeadlessRenderOpts {
            width: 1200,
            height: 840,
            quad,
            preset,
            bg_color: bg,
            grid_color: grid,
            edge_color: edge,
            accent_color: accent,
            ..HeadlessRenderOpts::default()
        }
        .with_caliper(m.clone());
        let png = parts_view::render_mesh_png(&loaded.mesh, &opts).map_err(err_json)?;
        let out_path = PathBuf::from(&out_str);
        write_output_file(&out_path, &png).map_err(err_json)?;
        (Some(out_path.display().to_string()), Some(png.len()))
    } else {
        (None, None)
    };

    let mut payload = caliper_measurement_json(&m);
    if let Some(obj) = payload.as_object_mut() {
        obj.insert("file".into(), json!(file));
        obj.insert("title".into(), json!(loaded.doc.title));
        obj.insert("out".into(), json!(rendered_out));
        obj.insert("bytes".into(), json!(rendered_bytes));
    }
    Ok(payload)
}

fn call_parts_drawing(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let paper_str = optional_str(args, "paper")?.unwrap_or_else(|| "a3".into());
    let proj_str = optional_str(args, "projection")?.unwrap_or_else(|| "third".into());
    let rev = optional_str(args, "rev")?.unwrap_or_else(|| "A".into());
    let include_hidden_lines = optional_bool(args, "include_hidden")?.unwrap_or(true);
    let out_opt = optional_str(args, "out")?;
    let overrides = parse_params_map(args.get("params"))?;

    let paper = match paper_str.to_ascii_lowercase().as_str() {
        "a3" | "a3-landscape" => DrawingPaperSize::A3Landscape,
        "a4" | "a4-landscape" => DrawingPaperSize::A4Landscape,
        other => {
            return Err(err_json(format!(
                "unknown paper '{other}' (expected a3|a4)"
            )));
        }
    };
    let projection = match proj_str.to_ascii_lowercase().as_str() {
        "third" | "third-angle" | "asme" => ProjectionAngle::ThirdAngle,
        "first" | "first-angle" | "iso" => ProjectionAngle::FirstAngle,
        other => {
            return Err(err_json(format!(
                "unknown projection '{other}' (expected third|first)"
            )));
        }
    };

    let loaded = load_model(&file, &overrides).map_err(err_json)?;
    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");
    let out_path = out_opt
        .map(PathBuf::from)
        .unwrap_or_else(|| std::env::temp_dir().join(format!("parts_mcp_drawing_{stem}.pdf")));
    let fab = parts_fab::plan_build(&loaded.doc, &loaded.mesh, 0.5);
    let opts = DrawingOptions {
        paper,
        projection,
        revision: rev.clone(),
        include_hidden_lines,
        ..DrawingOptions::default()
    };

    let report =
        parts_fab::write_engineering_drawing_pdf(&out_path, &loaded.doc, &loaded.mesh, &fab, &opts)
            .map_err(err_json)?;
    let kb = (report.pdf_bytes as f64 / 1024.0).max(0.1);

    Ok(json!({
        "file": file,
        "title": loaded.doc.title,
        "out": out_path.display().to_string(),
        "paper": paper.code(),
        "projection": projection.label(),
        "revision": rev,
        "include_hidden_lines": include_hidden_lines,
        "scale_label": report.scale_label,
        "scale_ratio": report.scale_ratio,
        "visible_edges": report.visible_edges,
        "hidden_edges": report.hidden_edges,
        "outer_dims_mm": report.outer_dims_mm,
        "bore_callouts": report.bore_callouts,
        "datum_count": report.datum_count,
        "bom_rows": report.bom_rows,
        "pdf_bytes": report.pdf_bytes,
        "pdf_kb": (kb * 10.0).round() / 10.0,
        "report": report,
    }))
}

fn call_parts_cam(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let post_opt = optional_str(args, "post")?;
    let step_opt = optional_f32(args, "step")?.map(|v| v.clamp(0.0, 1.0));
    let out_opt = optional_str(args, "out")?;
    let sheet_opt = optional_str(args, "setup_sheet")?;
    let overrides = parse_params_map(args.get("params"))?;

    let post_override = match post_opt.as_deref() {
        Some(p) => Some(multiphysics::parse_cnc_post(p).map_err(err_json)?),
        None => None,
    };

    let loaded = load_model(&file, &overrides).map_err(err_json)?;
    let bundle = multiphysics::run_cam_suite(&loaded.doc, &loaded.mesh, post_override);
    let prog = &bundle.program;
    let ver = &prog.verification;
    let phys = &bundle.milling_physics;

    let step_snapshot = step_opt.map(|f| {
        let g = parts_fab::simulate_dexel_stock(prog, f);
        json!({
            "step": f,
            "removed_cm3": g.removed_volume_cm3(),
            "rest_material_cm3": g.rest_material_volume_cm3(),
            "max_gouge_mm": g.max_gouge_mm(),
            "clamp_collisions": g.clamp_collision_count,
        })
    });

    if let Some(ref p_str) = out_opt {
        let p = PathBuf::from(p_str);
        if let Some(parent) = p.parent()
            && !parent.as_os_str().is_empty()
        {
            std::fs::create_dir_all(parent)
                .map_err(|e| err_json(format!("failed to create {}: {e}", parent.display())))?;
        }
        parts_fab::write_cnc_gcode(&p, prog).map_err(err_json)?;
    }
    if let Some(ref s_str) = sheet_opt {
        write_output_file(Path::new(s_str), prog.setup_sheet_md.as_bytes()).map_err(err_json)?;
    }

    let ops: Vec<Value> = prog
        .operations
        .iter()
        .map(|op| {
            json!({
                "index": op.index,
                "name": op.name,
                "kind": format!("{:?}", op.kind),
                "tool_number": op.tool.number,
                "tool_name": op.tool.name,
                "tool_diameter_mm": op.tool.diameter_mm,
                "rpm": op.rpm,
                "feed_mm_min": op.feed_mm_min,
                "mrr_cm3_min": op.mrr_cm3_min,
                "spindle_power_kw": op.spindle_power_kw,
                "tool_deflection_um": op.tool_deflection_um,
                "est_time_sec": op.est_time_sec,
                "move_count": op.moves.len(),
            })
        })
        .collect();

    Ok(json!({
        "file": file,
        "title": prog.part_title,
        "post": multiphysics::cam_post_label(prog.post),
        "passed": bundle.passed,
        "gouge_free": ver.gouge_free,
        "max_gouge_mm": ver.max_gouge_mm,
        "clamp_clear": ver.clamp_clear,
        "clamp_collisions": ver.clamp_collisions,
        "max_deflection_um": ver.max_deflection_um,
        "peak_spindle_kw": ver.peak_spindle_kw,
        "total_time_min": prog.total_time_min,
        "total_removed_cm3": prog.total_removed_cm3,
        "rest_material_cm3": prog.dexel.rest_material_volume_cm3(),
        "operations": ops,
        "diagnostics": ver.diagnostics,
        "milling_physics": {
            "analyzed_operation": bundle.analyzed_operation,
            "chipload_mm": phys.chipload_mm,
            "mrr_cm3_min": phys.mrr_cm3_min,
            "tangential_force_n": phys.tangential_force_n,
            "radial_force_n": phys.radial_force_n,
            "spindle_power_kw": phys.spindle_power_kw,
            "endmill_deflection_um": phys.endmill_deflection_um,
            "thin_wall_deflection_um": phys.thin_wall_deflection_um,
            "critical_ap_lim_mm": phys.critical_ap_lim_mm,
            "chatter_margin": phys.chatter_margin,
            "chatter_risk": phys.chatter_risk,
            "recommended_rpm": phys.recommended_rpm,
            "diagnostic": phys.diagnostic,
        },
        "step_snapshot": step_snapshot,
        "gcode_lines": prog.gcode.lines().count(),
        "out": out_opt,
        "setup_sheet": sheet_opt,
    }))
}

fn call_parts_solve(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let obj_str = optional_str(args, "objective")?.unwrap_or_else(|| "mass".into());
    let max_evals = match args.get("max_evals") {
        None | Some(Value::Null) => 80usize,
        Some(Value::Number(n)) => n
            .as_u64()
            .ok_or_else(|| err_json("argument 'max_evals' must be a positive integer".into()))?
            .clamp(4, 250) as usize,
        Some(_) => return Err(err_json("argument 'max_evals' must be an integer".into())),
    };
    let write_back = optional_bool(args, "write")?.unwrap_or(false);

    let objective = multiphysics::parse_solve_objective(&obj_str).map_err(err_json)?;
    let loaded = load_model(&file, &BTreeMap::new()).map_err(err_json)?;
    let report =
        multiphysics::run_parametric_solve(&loaded.doc, objective, max_evals).map_err(err_json)?;

    let mut written_path: Option<String> = None;
    if write_back && report.converged {
        let disk_path = loaded
            .doc
            .source_path
            .clone()
            .or_else(|| resolve_model_disk_path(&file))
            .ok_or_else(|| err_json("write=true requires a writable .parts file on disk".into()))?;
        let raw = std::fs::read_to_string(&disk_path)
            .map_err(|e| err_json(format!("failed to read {}: {e}", disk_path.display())))?;
        let updated = multiphysics::apply_solve_params_to_source(&raw, &report.best_param_map)
            .map_err(err_json)?;
        std::fs::write(&disk_path, updated.as_bytes())
            .map_err(|e| err_json(format!("failed to write {}: {e}", disk_path.display())))?;
        written_path = Some(disk_path.display().to_string());
    }

    Ok(json!({
        "file": file,
        "title": loaded.doc.title,
        "objective": multiphysics::solve_objective_label(objective),
        "written": written_path,
        "converged": report.converged,
        "mass_delta_pct": report.mass_delta_pct,
        "sf_delta_pct": report.sf_delta_pct,
        "constraints_fixed": report.constraints_fixed,
        "evaluations_used": report.evaluations_used,
        "best_param_map": report.best_param_map,
        "initial": report.initial,
        "best": report.best,
        "pareto_frontier": report.pareto_frontier,
        "summary": report.summary,
    }))
}

fn call_parts_decompile(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let out_opt = optional_str(args, "out")?;
    let opts = parts_lang::DecompileOptions {
        title: optional_str(args, "title")?,
        material: optional_str(args, "material")?,
        printer: optional_str(args, "printer")?,
        ..parts_lang::DecompileOptions::default()
    };

    let step_path = Path::new(&file);
    let report = parts_lang::decompile_step_file(step_path, &opts).map_err(err_json)?;
    let parsed = parts_lang::parse_parts(&report.source, None);
    let verified_compile = parsed.is_ok();
    let param_count = parsed.as_ref().map_or(0, |d| d.params.len());
    let sz = report.bounds.size();

    let step_features = parts_geom::load_external_cad(step_path)
        .ok()
        .map(|m| parts_geom::inspect_step_features(&m));
    let bores = step_features.as_ref().map_or(0, |f| f.bores);
    let bosses = step_features.as_ref().map_or(0, |f| f.bosses);
    let pockets = step_features.as_ref().map_or(0, |f| f.pockets);

    if let Some(ref out_s) = out_opt {
        write_output_file(Path::new(out_s), report.source.as_bytes()).map_err(err_json)?;
    }

    Ok(json!({
        "file": file,
        "out": out_opt,
        "verified_compile": verified_compile,
        "envelope_mm": [sz.x, sz.y, sz.z],
        "recognized_features": report.recognized_features,
        "bores": bores,
        "bosses": bosses,
        "pockets": pockets,
        "param_count": param_count,
        "warnings": report.warnings,
        "source": report.source,
    }))
}

fn call_parts_board(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let min_creepage_mm = optional_f32(args, "min_creepage")?.unwrap_or(2.5).max(0.1);
    let is_raw_pcb = Path::new(&file)
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("kicad_pcb"));

    let report = if is_raw_pcb {
        multiphysics::inspect_boards_from_doc_or_pcb(&file, None, min_creepage_mm)
            .map_err(err_json)?
    } else {
        let loaded = load_model(&file, &BTreeMap::new()).map_err(err_json)?;
        let base_dir = loaded.doc.source_path.as_deref().and_then(Path::parent);
        multiphysics::inspect_boards_from_doc_or_pcb(
            &file,
            Some((&loaded.doc, base_dir)),
            min_creepage_mm,
        )
        .map_err(err_json)?
    };

    serde_json::to_value(&report).map_err(|e| err_json(e.to_string()))
}

fn call_parts_review(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let cal_opt = optional_str(args, "cal")?;
    let overrides = parse_params_map(args.get("params"))?;
    let payload = build_review_payload(&file, cal_opt.as_deref().map(Path::new), &overrides)
        .map_err(|e| e.to_json_value())?;
    serde_json::to_value(&payload).map_err(|e| err_json(e.to_string()))
}

fn call_parts_set(args: &Map<String, Value>) -> Result<Value, Value> {
    let file = require_str(args, "file")?;
    let force = optional_bool(args, "force")?.unwrap_or(false);
    let run_check = optional_bool(args, "check")?.unwrap_or(false);
    let cal_opt = optional_str(args, "cal")?;

    let mut parsed: Vec<(String, f32, String)> = Vec::new();
    if let Some(arr_val) = args.get("assignments")
        && !arr_val.is_null()
    {
        let Some(arr) = arr_val.as_array() else {
            return Err(err_json(
                "argument 'assignments' must be an array of strings".into(),
            ));
        };
        for item in arr {
            let Some(raw) = item.as_str() else {
                return Err(err_json(
                    "each element of 'assignments' must be a string".into(),
                ));
            };
            let entry = parse_set_assignment(raw).map_err(err_json)?;
            parsed.push(entry);
        }
    }
    if let Some(params_val) = args.get("params")
        && !params_val.is_null()
    {
        let Some(obj) = params_val.as_object() else {
            return Err(err_json("argument 'params' must be an object".into()));
        };
        for (k, v) in obj {
            match v {
                Value::Number(n) => {
                    let Some(f) = n.as_f64() else {
                        return Err(err_json(format!("params.{k} must be a finite number")));
                    };
                    parsed.push((k.clone(), f as f32, String::new()));
                }
                Value::String(s) => {
                    let entry = parse_set_assignment(&format!("{k}={s}")).map_err(err_json)?;
                    parsed.push(entry);
                }
                _ => {
                    return Err(err_json(format!(
                        "params.{k} must be a number or unit string (e.g. \"5.5mm\")"
                    )));
                }
            }
        }
    }

    let payload = execute_set_params(
        &file,
        &parsed,
        force,
        run_check,
        cal_opt.as_deref().map(Path::new),
    )
    .map_err(|e| e.to_json_value())?;
    serde_json::to_value(&payload).map_err(|e| err_json(e.to_string()))
}

// ============================================================================
// Model Loading & JSON Argument Helpers
// ============================================================================

struct LoadedModel {
    doc: PartDoc,
    mesh: SceneMesh,
    sidecar: SidecarView,
}

fn load_model(file: &str, overrides: &BTreeMap<String, f32>) -> Result<LoadedModel, String> {
    load_model_at(file, overrides, 0.0)
}

fn load_model_at(
    file: &str,
    overrides: &BTreeMap<String, f32>,
    latch_deg: f32,
) -> Result<LoadedModel, String> {
    let (doc, mesh, sidecar) = load_model_for_cli_at(file, overrides, latch_deg)?;
    Ok(LoadedModel { doc, mesh, sidecar })
}

fn require_str(args: &Map<String, Value>, key: &str) -> Result<String, Value> {
    args.get(key)
        .and_then(Value::as_str)
        .map(str::to_string)
        .ok_or_else(|| err_json(format!("missing required string argument '{key}'")))
}

fn optional_str(args: &Map<String, Value>, key: &str) -> Result<Option<String>, Value> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) => Ok(Some(s.clone())),
        Some(_) => Err(err_json(format!("argument '{key}' must be a string"))),
    }
}

fn optional_bool(args: &Map<String, Value>, key: &str) -> Result<Option<bool>, Value> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Bool(b)) => Ok(Some(*b)),
        Some(_) => Err(err_json(format!("argument '{key}' must be a boolean"))),
    }
}

fn optional_f32(args: &Map<String, Value>, key: &str) -> Result<Option<f32>, Value> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v
            .as_f64()
            .map(|n| Some(n as f32))
            .ok_or_else(|| err_json(format!("argument '{key}' must be a number"))),
    }
}

fn parse_params_map(raw: Option<&Value>) -> Result<BTreeMap<String, f32>, Value> {
    let mut out = BTreeMap::new();
    let Some(val) = raw else {
        return Ok(out);
    };
    if val.is_null() {
        return Ok(out);
    }
    let Some(obj) = val.as_object() else {
        return Err(err_json("argument 'params' must be an object".into()));
    };
    for (k, v) in obj {
        let Some(num) = v.as_f64() else {
            return Err(err_json(format!("params.{k} must be a number")));
        };
        out.insert(k.clone(), num as f32);
    }
    Ok(out)
}

fn write_output_file(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create {}: {e}", parent.display()))?;
    }
    std::fs::write(path, bytes).map_err(|e| format!("failed to write {}: {e}", path.display()))
}

fn err_json(msg: String) -> Value {
    json!({ "error": msg })
}

fn jsonrpc_ok(id: Value, result: Value) -> String {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "result": result
    })
    .to_string()
}

fn jsonrpc_error(id: Value, code: i32, message: String) -> String {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": {
            "code": code,
            "message": message
        }
    })
    .to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn temp_path(name: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("parts_mcp_test_{nanos}_{name}"))
    }

    fn parse_resp(line: &str) -> Value {
        let resp = handle_jsonrpc_line(line).expect("expected JSON-RPC response");
        serde_json::from_str(&resp).expect("valid JSON response")
    }

    fn extract_tool_json(resp: &Value) -> (Value, bool) {
        let result = resp.get("result").expect("result object");
        let is_err = result
            .get("isError")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let text = result["content"][0]["text"]
            .as_str()
            .expect("content[0].text string");
        let body: Value = serde_json::from_str(text).expect("tool JSON text");
        (body, is_err)
    }

    #[test]
    fn mcp_lifecycle_initialize_notification_ping_and_tools_list() {
        let init = parse_resp(
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"test","version":"0.1"}}}"#,
        );
        assert_eq!(init["result"]["protocolVersion"], "2024-11-05");
        assert_eq!(init["result"]["serverInfo"]["name"], "parts");
        assert!(init["result"]["capabilities"]["tools"].is_object());

        // Notifications return None
        assert!(
            handle_jsonrpc_line(r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#)
                .is_none()
        );
        assert!(handle_jsonrpc_line("   ").is_none());

        // Ping returns empty object
        let ping = parse_resp(r#"{"jsonrpc":"2.0","id":"p1","method":"ping"}"#);
        assert_eq!(ping["id"], "p1");
        assert_eq!(ping["result"], json!({}));

        // tools/list returns exact 53 verbs
        let listed = parse_resp(r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#);
        let tools = listed["result"]["tools"].as_array().unwrap();
        let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
        assert_eq!(
            names,
            vec![
                "parts_check",
                "parts_inspect",
                "parts_render",
                "parts_diff",
                "parts_notes",
                "parts_try",
                "parts_cnc",
                "parts_unfold",
                "parts_optimize",
                "parts_multiphysics",
                "parts_measure",
                "parts_drawing",
                "parts_cam",
                "parts_solve",
                "parts_decompile",
                "parts_board",
                "parts_review",
                "parts_set",
                "parts_mold",
                "parts_scan_diff",
                "parts_circuit",
                "parts_sim",
                "parts_factory",
                "parts_pr_pack",
                "parts_em",
                "parts_mpm",
                "parts_multiphase",
                "parts_battery",
                "parts_iga",
                "parts_compressible",
                "parts_durability",
                "parts_train_surrogate",
                "parts_comply",
                "parts_feel",
                "parts_ergo",
                "parts_env",
                "parts_pack",
                "parts_metal_fab",
                "parts_linkage",
                "parts_repair",
                "parts_lca",
                "parts_clone",
                "parts_buckle",
                "parts_dem",
                "parts_tribology",
                "parts_vibe",
                "parts_rad",
                "parts_mag",
                "parts_wave_optics",
                "parts_plasma",
                "parts_frontiers_verify",
                "parts_hand_status",
                "parts_xr_status",
            ]
        );
    }

    #[test]
    fn mcp_check_and_inspect_tools_work_end_to_end() {
        // Default bearing-block passes
        let resp = parse_resp(
            r#"{"jsonrpc":"2.0","id":10,"method":"tools/call","params":{"name":"parts_check","arguments":{"file":"bearing-block"}}}"#,
        );
        let (body, is_err) = extract_tool_json(&resp);
        assert!(!is_err);
        assert_eq!(body["passed"], true);
        assert_eq!(body["exit_code"], 0);

        // Narrow pitch fails #CLASH!
        let clash_resp = parse_resp(
            r#"{"jsonrpc":"2.0","id":11,"method":"tools/call","params":{"name":"parts_check","arguments":{"file":"bearing-block","params":{"pitch":34.0}}}}"#,
        );
        let (clash_body, is_err) = extract_tool_json(&clash_resp);
        assert!(!is_err);
        assert_eq!(clash_body["passed"], false);
        assert_eq!(clash_body["exit_code"], 1);
        assert!(clash_body["report"]["fail_count"].as_u64().unwrap() > 0);

        // Inspect summary + single face + missing face (#REF!)
        let insp = parse_resp(
            r#"{"jsonrpc":"2.0","id":12,"method":"tools/call","params":{"name":"parts_inspect","arguments":{"file":"bearing-block","face":"housing.seat"}}}"#,
        );
        let (insp_body, is_err) = extract_tool_json(&insp);
        assert!(!is_err);
        assert_eq!(insp_body["face"]["path"], "housing.seat");

        let bad_face = parse_resp(
            r#"{"jsonrpc":"2.0","id":13,"method":"tools/call","params":{"name":"parts_inspect","arguments":{"file":"bearing-block","face":"no.such.face"}}}"#,
        );
        let (bad_body, is_err) = extract_tool_json(&bad_face);
        assert!(is_err);
        assert_eq!(bad_body["code"], "#REF!");
    }

    #[test]
    fn mcp_diff_detects_shifted_bores_and_renders_png() {
        let diff_png = temp_path("diff.png");
        let req = json!({
            "jsonrpc": "2.0",
            "id": 20,
            "method": "tools/call",
            "params": {
                "name": "parts_diff",
                "arguments": {
                    "file": "bearing-block",
                    "params": { "pitch": 62.0 },
                    "out": diff_png.display().to_string()
                }
            }
        });
        let resp = parse_resp(&req.to_string());
        let (body, is_err) = extract_tool_json(&resp);
        assert!(!is_err, "parts_diff error: {body}");
        assert_eq!(body["diff"]["changed"], true);
        let iou = body["volumetric_iou"].as_f64().unwrap();
        assert!(iou > 0.0 && iou < 1.0, "expected partial IoU, got {iou}");
        assert!(body["volume_delta_mm3"].as_f64().unwrap() > 0.0);
        let bbox_delta = body["bbox_delta_mm"].as_array().unwrap();
        assert!((bbox_delta[0].as_f64().unwrap() - 8.0).abs() < 0.2);

        let shifted = body["shifted_faces"].as_array().unwrap();
        assert!(
            shifted
                .iter()
                .any(|f| f.as_str() == Some("housing.mounts[left]")),
            "expected housing.mounts[left] in shifted_faces: {shifted:?}"
        );
        let bore_drifts = body["bore_drifts"].as_array().unwrap();
        assert!(
            bore_drifts
                .iter()
                .any(|b| b["face_path"] == "housing.mounts[left]"
                    && (b["center_shift_mm"].as_f64().unwrap() - 4.0).abs() < 0.05),
            "expected 4.0 mm bore shift for pitch 54 -> 62: {bore_drifts:?}"
        );
        assert!(diff_png.is_file());
        let png_bytes = std::fs::read(&diff_png).unwrap();
        assert_eq!(&png_bytes[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        let _ = std::fs::remove_file(&diff_png);
    }

    #[test]
    fn mcp_render_and_notes_roundtrip_over_serve_io() {
        let model_path = temp_path("sample.parts");
        std::fs::write(&model_path, parts_lang::sample_bearing_block_source()).unwrap();
        let render_png = temp_path("quad.png");

        let batch = format!(
            "{}\n{}\n{}\n",
            json!({
                "jsonrpc": "2.0",
                "id": 30,
                "method": "tools/call",
                "params": {
                    "name": "parts_render",
                    "arguments": {
                        "file": model_path.display().to_string(),
                        "views": "quad",
                        "dfm": true,
                        "theme": "latte",
                        "out": render_png.display().to_string()
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 31,
                "method": "tools/call",
                "params": {
                    "name": "parts_notes",
                    "arguments": {
                        "file": model_path.display().to_string(),
                        "action": "add",
                        "face": "housing.seat",
                        "text": "Verify bearing press clearance",
                        "author": "mcp-test"
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 32,
                "method": "tools/call",
                "params": {
                    "name": "parts_notes",
                    "arguments": {
                        "file": model_path.display().to_string(),
                        "action": "list"
                    }
                }
            }),
        );

        let mut out_buf = Vec::new();
        let code = serve_io(Cursor::new(batch.as_bytes()), &mut out_buf);
        assert_eq!(code, 0);

        let out_str = String::from_utf8(out_buf).unwrap();
        let lines: Vec<&str> = out_str.lines().collect();
        assert_eq!(lines.len(), 3);

        let r0: Value = serde_json::from_str(lines[0]).unwrap();
        let (render_body, is_err) = extract_tool_json(&r0);
        assert!(!is_err);
        assert_eq!(render_body["views"], "quad");
        assert_eq!(render_body["mode"], "dfm");
        assert!(render_png.is_file());

        let r1: Value = serde_json::from_str(lines[1]).unwrap();
        let (add_body, is_err) = extract_tool_json(&r1);
        assert!(!is_err);
        assert_eq!(add_body["persisted"], true);
        assert_eq!(add_body["pin"]["face"], "housing.seat");

        let r2: Value = serde_json::from_str(lines[2]).unwrap();
        let (list_body, is_err) = extract_tool_json(&r2);
        assert!(!is_err);
        let pins = list_body["pins"].as_array().unwrap();
        assert!(
            pins.iter()
                .any(|p| p["text"] == "Verify bearing press clearance")
        );

        let _ = std::fs::remove_file(&render_png);
        let _ = std::fs::remove_file(model_path.with_extension("view.toml"));
        let _ = std::fs::remove_file(&model_path);
    }

    #[test]
    fn mcp_check_respects_cal_profile_and_strict_non_inheritance() {
        let v_only_path = temp_path("cal_v_only.toml");
        let full_path = temp_path("cal_full.toml");

        let mut cal_v = parts_proof::default_calibration();
        cal_v.horizontal_bore = None;
        parts_proof::save_calibration(&cal_v, &v_only_path).unwrap();

        let cal_full = parts_proof::default_calibration();
        parts_proof::save_calibration(&cal_full, &full_path).unwrap();

        // Bearing block has a horizontal bearing seat -> vertical-only cal fails #CAL!
        let req_v = json!({
            "jsonrpc": "2.0",
            "id": 40,
            "method": "tools/call",
            "params": {
                "name": "parts_check",
                "arguments": {
                    "file": "bearing-block",
                    "cal": v_only_path.display().to_string()
                }
            }
        });
        let resp_v = parse_resp(&req_v.to_string());
        let (body_v, is_err_v) = extract_tool_json(&resp_v);
        assert!(!is_err_v);
        assert_eq!(body_v["passed"], false);
        assert_eq!(body_v["exit_code"], 1);

        // Full V+H calibration passes cleanly
        let req_full = json!({
            "jsonrpc": "2.0",
            "id": 41,
            "method": "tools/call",
            "params": {
                "name": "parts_check",
                "arguments": {
                    "file": "bearing-block",
                    "cal": full_path.display().to_string()
                }
            }
        });
        let resp_full = parse_resp(&req_full.to_string());
        let (body_full, is_err_full) = extract_tool_json(&resp_full);
        assert!(!is_err_full);
        assert_eq!(body_full["passed"], true);
        assert_eq!(body_full["exit_code"], 0);

        let _ = std::fs::remove_file(&v_only_path);
        let _ = std::fs::remove_file(&full_path);
    }

    #[test]
    fn mcp_try_and_fea_render_succeed_end_to_end() {
        let fea_png = temp_path("mcp_fea.png");
        let try_png = temp_path("mcp_try.png");

        let try_req = json!({
            "jsonrpc": "2.0",
            "id": 50,
            "method": "tools/call",
            "params": {
                "name": "parts_try",
                "arguments": {
                    "file": "cable-clip",
                    "out": try_png.display().to_string()
                }
            }
        });
        let try_resp = parse_resp(&try_req.to_string());
        let (try_body, is_err) = extract_tool_json(&try_resp);
        assert!(!is_err, "parts_try error: {try_body}");
        assert_eq!(try_body["passed"], true);
        assert!(try_body["fea"]["element_count"].as_u64().unwrap() > 50);
        assert!(try_png.is_file());

        let render_req = json!({
            "jsonrpc": "2.0",
            "id": 51,
            "method": "tools/call",
            "params": {
                "name": "parts_render",
                "arguments": {
                    "file": "geared-latch",
                    "fea": true,
                    "latch": 30.0,
                    "out": fea_png.display().to_string()
                }
            }
        });
        let render_resp = parse_resp(&render_req.to_string());
        let (render_body, is_err) = extract_tool_json(&render_resp);
        assert!(!is_err, "parts_render fea error: {render_body}");
        assert_eq!(render_body["mode"], "fea");
        assert!(render_body["fea"]["element_count"].as_u64().unwrap() > 50);
        assert!(fea_png.is_file());

        let _ = std::fs::remove_file(&try_png);
        let _ = std::fs::remove_file(&fea_png);
    }
}
