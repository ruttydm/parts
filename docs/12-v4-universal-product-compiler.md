# Universal physical product compiler · v4.0.0

Start with the [quad drone pod](../samples/quad-drone-pod/quad-drone-pod.parts).
Increase `yoke_t` from 8 to 9 mm. The root binds that value to `cheek_t` in
[the CNC yoke](../samples/quad-drone-pod/gimbal-yoke.parts). Both cheeks grow
outward by 1 mm. Their inner faces stay at Y = ±15 mm, leaving 1 mm on each
side of the 28 mm sensor. The pitch axis still passes through (73, 0, 29) mm.
This makes a small, measurable test of import binding, placement and motion.

The project is an offline engineering fixture. It models a battery enclosure,
a controller stack and a sensor envelope. The PCB is unrouted, the harness
shows two conductors and the mass excludes the flight battery. Do not
fabricate or energize the board from this sample.

## Project contract

Run from the repository root with a v4 `parts` binary on PATH.

```sh
dir=samples/quad-drone-pod
pod="$dir/quad-drone-pod.parts"
parts check "$pod" --json
parts test "$dir/quad-drone-pod.parttest" --junit pod.xml --json
parts factory "$pod" --config "$dir/factory.toml" --qty 1,10,100,1000,10000 --json
```

1. Call `parts_lang::parse_parts(source, Some(path))` with the root path so
   board and module references resolve relative to the project. Reject errors
   in the returned `PartDoc.unit_errors` or `ref_errors` as well as `Err`.
2. Call `parts_lang::parse_v4_declarations(source)` on the same text. It
   returns `V4Declarations` directly. Reject a nonempty `errors` vector before
   using a partial result. The ordinary AST retains all `must` clauses.
3. Build the nominal `SceneMesh` with `parts_lang::build_scene(&doc)`. Use
   `build_scene_for_doc` for parameter overrides and articulation. Preserve
   part IDs within a build and semantic face paths between builds. Load the
   [camera and three review pins](../samples/quad-drone-pod/quad-drone-pod.view.toml)
   with `parts_lang::load_sidecar` and resolve each pin against the new mesh.
4. Run the relevant domain engines. `parts_proof::evaluate_with_options`
   supplies the base physical checks. A successful parse, a watertight mesh
   and a passing test matrix each establish different facts. Inspect the
   separate mold, power, motion, optical, RF and cost reports.

### Declaration grammar

The [v4 parser](../crates/parts-lang/src/v4_dsl.rs) accepts one each of
`mold`, `circuit`, `controller` and `factory`. Each `optics` or `rf` block
requires a quoted name unique within its kind. Fields are comma-separated.
Omission leaves an `Option` empty. Duplicate fields, unknown fields and
non-finite numbers are errors. Block values are literals. Use the geometry
expression language for parametric dimensions.

| Block | Accepted fields and units | Typed rule in the pod |
| --- | --- | --- |
| `mold` | `pull` signed axis, `min_draft` deg, quoted `polymer` and `steel`, positive `cavities`, `gate` XYZ | `must draft >= 1.5 deg` |
| `circuit` | quoted `battery`, `bus_v` V, `max_current` A, `mosfet_rds` mOhm | `must keep ampacity` |
| `controller` | `mode` identifier, numeric `kp`, `ki`, `kd`, positive `dt` and `duration` in ms or s | Check the simulation trajectory and stability margin |
| `optics "front_lidar"` | `kind` identifier, `origin` XYZ, `dir` vector, `fov_h` and `fov_v` deg | `must clear fov "front_lidar"` |
| `rf "elrs_24g"` | numeric `freq_ghz`, `origin` XYZ, `keepout` mm | `must clear rf "elrs_24g"` |
| `factory` | positive integer `quantities` array, quoted `region` and `provider` | `must unit_cost <= 180 EUR at 100` |

XYZ coordinates in these blocks use three bare numbers in millimetres.
Directions are dimensionless. For example, `origin: (84, 0, 29)` places
the emitter 1 mm beyond the sensor's +X face. The board declaration uses
the dimensional assembly syntax `at: (0, 0, 12 mm)`.

## Six engineering pillars

The links below point to the owning modules. Public functions are re-exported
at the corresponding crate root. Signatures use Rust type names, omit
argument names and preserve argument order. The CLI and MCP adapters live in
the seventh crate, [parts-cli](../crates/parts-cli/src/cli/mod.rs).

### 1. Analytic boundaries and persistent faces

[parts-geom / exact_brep](../crates/parts-geom/src/exact_brep/mod.rs)
validates topology and works on supported analytic surfaces. Boolean reports
carry the native solid, evaluated mesh, volume change, edge counts and
extended trims. Preserve `extended_trims` for non-circular cylinder seams.
A display arc cannot reproduce the full intersection. Keep the oriented
shell mesh for cavity mass properties and the blend patches for fillet
evaluation. Propagate unsupported-operation diagnostics to the caller.

```text
exact_surface_intersections(&AnalyticSurface, &AnalyticSurface) -> Result<Vec<SurfaceIntersection>, String>
trimmed_nurbs_intersections(&TrimmedNurbsFace, &TrimmedNurbsFace, f64) -> Vec<IntersectionCurve>
exact_brep_boolean(&BRepSolid, &BRepSolid, BooleanOp, &str) -> Result<ExactBooleanReport, String>
exact_shell_solid(&BRepSolid, &ShellSpec, &str) -> Result<ShellReport, String>
exact_multi_edge_fillet(&BRepSolid, &[EdgeFilletSpec], &str) -> Result<MultiFilletReport, String>
apply_draft_angles(&BRepSolid, &DraftSpec, &str) -> Result<BRepSolid, String>
audit_draft_angles(&SceneMesh, Vec3, f32) -> DraftReport
```

The sample uses the DSL's `draft` and `subtract` operations. Both rounded
profiles widen toward the open rim. Raising the inner tool by `shell_wall`
leaves a floor and keeps the inner walls tapered. The nominal assembly
contains 46 closed bodies. A manifold check alone gives no guarantee that
every operation used the exact kernel.

### 2. Injection tools, simultaneous machining and turning

[parts-fab / mold](../crates/parts-fab/src/mold/mod.rs) selects the largest
printed body by volume unless `MoldBlockSpec.part_id` selects a component.
Confirm the returned `parting.part_id` before reviewing a multi-body job.
The tool compiler finds a parting plane, audits face draft and hidden
regions, selects an exposed gate, builds core and cavity blocks and routes
cooling around the sprue. It currently builds a single impression. The
declared gate and cavity count describe intent. Inspect the actual gate
and fill report before accepting the tool.

```text
find_optimal_parting_plane(&SceneMesh, Option<Vec3>) -> Result<PartingLine, String>
audit_moldability(&SceneMesh, &PartingLine, f32) -> Result<MoldDraftAudit, String>
simulate_mold_fill(&SceneMesh, &[Vec3], MoldPolymer, f32, Vec3) -> Result<MoldFillReport, String>
plan_conformal_cooling(&SceneMesh, &PartingLine, f32, bool, f32, MoldPolymer) -> Result<CoolingChannelPlan, String>
compile_injection_mold(&SceneMesh, &MoldBlockSpec) -> Result<MoldToolingResult, String>
plan_5axis_cam(&SceneMesh, &Cam5xOptions) -> Result<Cam5xToolpath, String>
check_5axis_holder_collisions(&SceneMesh, &[FiveAxisPoint], &SpindleHolderEnvelope) -> Result<Vec<HolderCollision>, String>
plan_cnc_lathe(&SceneMesh, &LatheOptions) -> Result<LatheProgram, String>
```

[parts-fab / cam5x](../crates/parts-fab/src/cam5x/mod.rs) plans swarf or
flowline passes with AC trunnion or BC head/table kinematics. Each
`FiveAxisPoint` carries a tool tip, axis and rotary angles. Recheck the
holder against the staged mesh after tilt adjustments. The check samples
poses and excludes cutting flutes. Turning expects rotational stock, with
Z zero on the front face and negative Z toward the chuck.

**Tooling review for the pod.** The nominal PA66/P20 run fills the sampled
volume and clears the 1.5° draft threshold. The wall chord ratio still
triggers `#SINK!`. The default swarf holder also intersects the yoke during
the assembly recheck. Inspect the floor transition, separate the machining
setups and recheck the holder before releasing any machine program.

### 3. Metrology and hardware tests

[parts-proof / metrology](../crates/parts-proof/src/metrology/mod.rs)
accepts PLY, STL, XYZ and CSV point data in mm. Trimmed ICP estimates pose.
Inspection retains deviations excluded from the pose fit. Review RMS, signed
tails, coverage and geometric tolerances together. Grey vertices have no
measurement. A synthetic scan exercises the algorithm and carries no
evidence of machine accuracy.

```text
load_point_cloud(impl AsRef<Path>) -> Result<PointCloud, String>
run_scan_diff(&SceneMesh, &PointCloud, &ScanDiffOptions) -> ScanDiffReport
fit_machine_calibration_from_scan(&ScanDiffReport, &CalibrationProfile) -> Result<MachineCalibrationFit, String>
parse_caliper_stream(impl AsRef<[u8]>) -> Result<Vec<CaliperReading>, String>
reconcile_caliper_against_nominal(&CaliperReading, f32, f32) -> Option<CheckItem>
parse_parttest(&str) -> Result<TestSuite, String>
run_parttest(impl AsRef<Path>) -> Result<TestSuiteReport, String>
run_test_suite_with_options(&TestSuite, &Path, &TestBenchOptions) -> Result<TestSuiteReport, String>
to_junit_xml(&TestSuiteReport) -> String
```

The [testbench](../crates/parts-proof/src/testbench.rs) resolves the target
relative to the suite. The [pod matrix](../samples/quad-drone-pod/quad-drone-pod.parttest)
crosses −20, 25 and 60 °C with 3.2, 3.6 and 4.0 mm walls. Each case checks
the base proof, a 1.6 mm minimum wall and a 280 g mass ceiling. Mass is
evaluated before scaling. The runner multiplies length parameters by
`1 + alpha_per_k × (temp_c − reference_temp_c)`. Literal dimensions and
imported board geometry stay fixed. The wall result is the minimum over
eligible printed parts, which can be the bearing sleeve.

All nine cases pass with the default `bambu-p1s-petg` corner. This is a
geometry regression. Supply a measured PA66 `PrinterCorner` and expansion
coefficient through `TestBenchOptions` before drawing material conclusions.

### 4. Circuit power, joint dynamics and harness life

[parts-sim / circuit](../crates/parts-sim/src/circuit/mod.rs) uses modified
nodal analysis for DC operating points. [parts-sim / multibody](../crates/parts-sim/src/multibody/mod.rs)
uses spatial vectors, recursive Newton–Euler inverse dynamics and the
articulated-body algorithm for forward dynamics. Geometry enters in mm.
Robot link offsets, inertia, time and angular state use SI units.

```text
parse_kicad_pcb(&str) -> Result<KicadBoard, String>                          [parts_geom]
check_pcb_creepage(&KicadBoard, f32) -> CreepageReport                      [parts_geom]
evaluate_doc_harness(&PartDoc, &SceneMesh) -> Option<HarnessReport>          [parts_lang]
solve_dc_mna(&[CircuitComponent]) -> Result<MnaSolution, String>
analyze_mechatronic_power(&KicadBoard, &HarnessReport, &PowerBudgetSpec) -> Result<CircuitPowerReport, String>
rnea_inverse_dynamics(&ArticulatedTree, &[f64], &[f64], &[f64]) -> Result<Vec<f64>, String>
aba_forward_dynamics(&ArticulatedTree, &[f64], &[f64], &[f64]) -> Result<Vec<f64>, String>
rk4_step(&ArticulatedTree, &mut [f64], &mut [f64], &[f64], f64) -> Result<(), String>
run_closed_loop_simulation(&ArticulatedTree, &mut ControllerConfig<'_>) -> Result<ClosedLoopSimReport, String>
analyze_harness_flex_fatigue(&HarnessReport, &HarnessFlexSpec) -> Result<HarnessFlexFatigueReport, String>
export_mujoco_mjcf(&ArticulatedTree) -> Result<String, String>
export_ros2_sdf(&ArticulatedTree) -> Result<String, String>
export_isaac_usd(&ArticulatedTree) -> Result<String, String>
```

**Board registration.** The [KiCad 8 fixture](../samples/quad-drone-pod/flight-controller.kicad_pcb)
has a 44 × 44 × 1.6 mm FR4 substrate. Subtract the Edge.Cuts centre
(122, 122) and flip Y. H1 becomes (−15.25, 15.25) mm, coincident with the
first frame bore. The four 3.2 mm drills match the default 30.5 mm pitch.
The standoffs span Z = 4 to 12 mm. J1 faces −Y, J2 faces −X and J3 faces +X.
U1 contributes 1.6 W and the 24 back-side MOSFETs contribute 0.35 W each.
Their sum matches the 10 W board fallback.

**Electrical evidence.** The importer checks 177 power-to-reference pad
pairs and finds a 3.40 mm minimum. J2 uses representative contacts on
7.2 mm centres with 3.8 mm pads. Tracks, pours, contact construction and
the true surface insulation path are outside this check. The circuit CLI
uses one motor equivalent, a 6S source, the identified feed and an ideal
return. The 15 A motor assumption gives about 21.61 V under load. Inspect
`#APPROX!` when trace dimensions are absent. Supply explicit `TraceSpec`
values to evaluate board copper.

**Motion evidence.** The yaw lock fixes the bridge to the sleeve. The Y
pitch joint allows ±20°. At 1 ms per step, the two-second PID test reaches
about 0.251 rad for a 0.25 rad command. The stability flag measures the
support margin. Inspect tracking error and fatigue separately. The straight
battery feed and 6.30 mm LiDAR bend pass their static limits of 14 and
6 mm respectively. The CLI's 10,000-cycle reversed-bend assumption flags
both wires. Verify which conductors actually flex and supply measured
strand and sweep data before using those life estimates.

### 5. Coupled fields, sensor clearance and spatial review

[parts-view / physics_v2](../crates/parts-view/src/physics_v2/mod.rs)
shares scene geometry with the renderer. The reduced-order blade model uses
a stationary flow correction. The acoustic grid estimates pressure transfer.
The CPU entry points and their `_gpu` counterparts expose the selected
backend in the report. Compare field values before comparing pixels.

```text
analyze_fsi_aero(&SceneMesh, &AeroFluidSpec, &PropellerBladeSpec) -> Result<FsiAeroReport, String>
analyze_fsi_aero_gpu(&SceneMesh, &AeroFluidSpec, &PropellerBladeSpec) -> Result<FsiAeroReport, String>
analyze_acoustics_fdtd(&SceneMesh, &AcousticSourceSpec) -> Result<AcousticReport, String>
analyze_acoustics_fdtd_gpu(&SceneMesh, &AcousticSourceSpec) -> Result<AcousticReport, String>
analyze_optics(&SceneMesh, &OpticalSensorSpec) -> Result<OpticsReport, String>
analyze_rf_keepout(&SceneMesh, &RfAntennaSpec) -> Result<RfKeepoutReport, String>
generate_spatial_pr_html(&PrPackInput) -> (String, PrPackReport)
```

- **Optics.** The CLI traces a circular cone using the horizontal aperture
  when both angles exist. At neutral pitch the pod's 70° cone has zero
  blocked rays in the 512-sample screen. A full gimbal sweep needs new
  sensor poses and clearance checks at the travel limits.
- **RF.** The screen derives reactive and Fresnel radii from frequency and
  link distance. Check those radii separately from the declared 12 mm
  keepout. Material classification precedes ray casting. An unclassified
  imported material such as `Epoxy Mold Compound` can return `#REF!` before
  the solver produces any sky-view result. Never interpret that as clearance.
- **Review.** [The PR pack](../crates/parts-view/src/pr_pack.rs) embeds
  triangle meshes, semantic face IDs, existing pins, spatial overlap and
  check, parameter, mass and cost deltas in local HTML. Compare the same
  inputs on both sides. The CLI uses quantity-one estimates for these
  deltas. Use the configured factory run for the 100-unit target.

### 6. Manufacturing economics and assembly instructions

[parts-lang / factory](../crates/parts-lang/src/factory/mod.rs) converts
each component to `PartGeometry`, compares eligible routes and adds bought
items and routed wire. For batch size Q, unit price is recurring cost plus
setup cost divided by Q. A crossing occurs when the extra setup charge is
covered by the recurring savings. Inspect `optimal` since a third process
can beat both of the compared routes.

```text
parse_parts(&str, Option<&Path>) -> Result<PartDoc, String>
parse_v4_declarations(&str) -> V4Declarations
parse_factory_toml(&str) -> Result<FactoryConfig, String>
export_factory_manifest_toml(&FactoryConfig) -> Result<String, String>
estimate_part_cost_all_processes(&PartGeometry, u32, Option<&FactoryConfig>) -> Result<PartCostEstimate, String>
compile_factory_economics(&PartDoc, &SceneMesh, &[u32], Option<&FactoryConfig>) -> AssemblyFactoryReport
generate_assembly_manual_md(&PartDoc, &SceneMesh) -> String
generate_interactive_assembly_manual_html(&PartDoc, &SceneMesh) -> String
```

The [local rate card](../samples/quad-drone-pod/factory.toml) implements
[`parts.factory/v1`](../crates/parts-lang/src/factory/protocol.rs).
It covers FDM, SLA, MJF, three- and five-axis CNC, sheet metal, PCBA and
injection molding. Explicit quantities override the config. Without a
config, the source `factory` block supplies defaults. The DIYMapper SKU
table prices imported components. U1's two display pin rows are included
in the IC price. The Abundance route is metadata. Neither field sends a
request or places an order.

At the nominal dimensions the example card estimates €145.95 per pod at
100 units, below the €180 target. The rate card is illustrative and the
sensor is a geometric envelope. Unpriced hardware is excluded from the
subtotal and reported in diagnostics. Always pass the rate card when
checking this sample's unit-cost rule.

## CLI contract

The [command schema](../crates/parts-cli/src/cli/schema.rs) records flags and
output fields. Append `--json` to each invocation. Exit 0 means the command
passed its own checks, 1 indicates a failed check and 2 indicates a usage
or input error. Preserve diagnostics even when the exit code is zero.

| Invocation | Evidence to inspect |
| --- | --- |
| `parts mold "$pod" --polymer pa66 --steel p20 --min-draft 1.5 --out-dir tool` | Selected body, core and cavity STEP/STL, draft, cooling, fill and report JSON |
| `parts cam5x "$dir/gimbal-yoke.parts" --mode swarf --machine ac` | Pose count, holder collisions and post output. Alternatives include `flowline` and `bc` |
| `parts lathe shaft.parts --thread M10x1.5 --post fanuc` | Supply a separate axisymmetric shaft. Check thread runout, features and cycle time |
| `parts scan-diff "$pod" --synthetic --tol 0.1` | Substitute a measured scan for `--synthetic` to inspect a build. `--cal-out` writes a calibration patch |
| `parts lab "$pod" --caliper "mount_pitch 30.5 mm" --tol 0.05` | Feature, measured value, nominal value and signed deviation |
| `parts sim "$pod" --duration 2 --export-mjcf pitch.xml` | Joint state, support margin and flex damage. Other exports use `--export-usd` and `--export-sdf` |
| `parts circuit "$pod" --battery 6S --capacity-mah 2200 --current-a 15` | Pack sag, branch heat, conductor ampacity and duty assumptions |
| `parts aero "$pod" --rpm 8000 --cruise-ms 12` | Assumed blade dimensions, thrust, flutter margin and sound pressure |
| `parts optics "$pod" --fov 70` | Per-sensor occlusion, transmission and offending faces |
| `parts rf "$pod" --freq-ghz 2.4` | Per-antenna sky view, radii, material errors and obstructing faces |
| `parts factory "$pod" --config "$dir/factory.toml" --manual assembly.html --manifest rates.toml` | Cost curve, crossings, lead times, manual and exported assumptions |
| `parts pr-pack "$pod" --base HEAD -o review.html` | Requires a tracked baseline. An explicit baseline file also works |
| `parts test "$dir/quad-drone-pod.parttest" --junit tests.xml` | Case failures, mass, wall and worst fractional margin |

## MCP contract

[The stdio server](../crates/parts-cli/src/mcp.rs) uses newline-delimited
JSON-RPC 2.0. Start `parts mcp`, initialize, then request `tools/list`.
Use the returned input schemas for `tools/call`. Inspect both the protocol
error and the tool's `isError` flag. The v4 contract consists of 24 tools.

| Group | Tool names |
| --- | --- |
| Proof and inspection | `parts_check`, `parts_inspect`, `parts_measure`, `parts_review` |
| Visual review | `parts_render`, `parts_diff`, `parts_notes`, `parts_drawing` |
| Analysis and design | `parts_try`, `parts_optimize`, `parts_multiphysics`, `parts_solve` |
| Manufacturing and editing | `parts_cnc`, `parts_unfold`, `parts_cam`, `parts_decompile`, `parts_board`, `parts_set` |
| v4 additions | `parts_mold`, `parts_scan_diff`, `parts_circuit`, `parts_sim`, `parts_factory`, `parts_pr_pack` |

The six new tools require `file` and use snake_case for CLI options.
For example, send this request as one line after initialization.

```json
{"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"parts_factory","arguments":{"file":"samples/quad-drone-pod/quad-drone-pod.parts","config":"samples/quad-drone-pod/factory.toml","qty":[1,100,1000]}}}
```

Decode the JSON string in `result.content[0].text` and check its `ok`,
`exit_code` and diagnostics. A successful JSON-RPC exchange can carry a
failed engineering check.

## Automated oracles

Run each integration target with `cargo test -p <crate> --test <target>`.
The target name is the linked file stem. These tests exercise independent
failure cases alongside the successful pod regression.

| Crate and target | Evidence |
| --- | --- |
| parts-geom · [exact_brep_v4_oracle](../crates/parts-geom/tests/exact_brep_v4_oracle.rs) | Analytic volumes, skew-cylinder trims, constant offsets, tangent corners and signed draft |
| parts-fab · [cam5x_mold_oracle](../crates/parts-fab/tests/cam5x_mold_oracle.rs) | Undercuts, disconnected short shots, holder recovery, rotary reconstruction and turning rejection |
| parts-proof · [metrology_testbench_oracle](../crates/parts-proof/tests/metrology_testbench_oracle.rs) | Known pose and bore shrink, malformed scans, caliper decoding, matrix cardinality and JUnit |
| parts-sim · [mechatronic_sim_oracle](../crates/parts-sim/tests/mechatronic_sim_oracle.rs) | Current balance, overloads, inverse/forward dynamics identity, energy, control, fatigue and robot exports |
| parts-view · [physics_v2_pr_pack_oracle](../crates/parts-view/tests/physics_v2_pr_pack_oracle.rs) | Shader validation, acoustic transfer, RF bands, cone occlusion, internal reflection, rendered pixels and offline HTML |
| parts-lang · [factory_v4_oracle](../crates/parts-lang/tests/factory_v4_oracle.rs) | Typed fields, bad units, duplicate declarations, process crossings, rate-card round trips and assembly manuals |

The CLI lifecycle test `mcp_lifecycle_initialize_notification_ping_and_tools_list`
checks the exact tool list. For a sample-level regression, require the nine
matrix cases, three resolved pins, four mounting drills, a nonzero creepage
pair count and a priced 100-unit row without missing-SKU diagnostics.
Keep outstanding domain findings visible alongside those results.
