# Hardware factory architecture · v3.0.0

Start with the [rover actuator](../samples/rover-actuator/rover-actuator.parts).
Change `flange_t` from 5 to 6 mm. The carrier grows by 1 mm and both gear
planes move up by 1 mm. The 608 seat, motor bolt pattern and controller stay
put. This is a useful regression test for parameter binding across files.

The unit of review is the resolved project. `parts-lang` parses the root,
evaluates dimensional expressions and binds imports. `parts-geom` supplies
the solids, board, wire sweeps and implicit surfaces. `parts-fab` plans
tool moves. `parts-sim` evaluates loads and searches the design space.
`parts-proof` records evidence against the declared limits. The CLI, MCP
server and review desk must identify the same source, parameters and faces.

## 1. CNC CAM, dexel replay and chatter

The rover has one billet named `cnc_housing`. Its top face is at Z = 10 mm.
At the default `housing_wall`, the 32 × 12 mm controller pocket ends at
Z = 4 mm. The spindle bore is centred at (0, 26) and the motor screws sit
on a 31 mm square. The setup in the source is deliberately explicit.

```parts
cam { post: grbl, stock_margin: 2 mm, vise_jaw: 8 mm }
must pass cam
must avoid gouge
```

1. **Select the workpiece.** `plan_cnc_cam` ranks eligible bodies by name
   (`cnc` or `machined`), then material. All bodies at the highest rank
   are selected. Check the stock bounds before trusting a multi-body job.
   The 6061-T6 tool library supplies initial feeds and speeds.
2. **Plan in setup coordinates.** Each indexed setup rotates about X then Y.
   Facing, adaptive pockets, contour finishing, helical bores, peck drilling
   and chamfers produce ordered `CamMove` records. XYZ are absolute millimetres.
   Arc IJ offsets are relative to the move start. Each operation carries its
   tool, feed, RPM, time, removal rate, power and deflection estimates.
3. **Replay the moves.** A dexel stores stock height along the setup Z axis
   at one XY sample. `simulate_dexel_stock` replays a fraction of the move
   count. Compare the cut field with the target for gouge depth and material
   left behind. Inspect `#GOUGE!` and `#CLAMP!` separately. A vertical field
   cannot qualify undercuts, holder clearance or machine travel.
4. **Screen the cut.** `analyze_milling_cut` computes feed per tooth,
   engagement-adjusted chip thickness, Kienzle forces, spindle torque and
   power, then estimates tool and wall deflection. The Altintas–Budak
   zero-order model uses one dominant mode. The chatter margin is limiting
   axial depth divided by programmed depth. Below 1 the cut is unstable in
   this model. A suggested stable RPM does not clear a `#DEFLECT!` finding.
   A recommendation of zero means no suitable peak was found.

The four source post names are `grbl`, `linuxcnc`, `haas` and `fanuc`.
Review the setup sheet, actual workholding and control dialect before
running any posted program. The planner and chatter screen are separate
computations. Keep the tool geometry, engagement and RPM consistent.

## 2. KiCad ECAD–MCAD and the 3D harness

The [KiCad 8 fixture](../samples/rover-actuator/foc-controller.kicad_pcb)
models a 52 × 38 × 1.6 mm controller. The importer takes the midpoint of
the Edge.Cuts bounds, subtracts it from each board coordinate and flips Y.
The placement adds the board's bottom-centre offset. For example, H1 at
(103.5, 103.5) becomes (−22.5, 15.5) locally and (−22.5, −7.5) on the
housing. All four 3.2 mm drills share coordinates with the rim and spacers.

| Port | Approach | Review face | Outside space reserved |
| --- | --- | --- | --- |
| J1, USB-C | −Y | `pcb.usb_c` | 18 mm |
| J2, XT30 | −X | `pcb.vin` | 20 mm |
| J3, JST-GH CAN | +X | `pcb.jst` | 16 mm |

`auto_cutouts: true` requests port openings. The importer gives each port
a cutout envelope and a separate plug envelope. Inspect both against the
finished housing. The rover leaves its sides open. The board declaration
specifies 8 W. The loader uses that figure as a fallback when no thermal
sites exist. Here U1 and U2 already carry 1.4 W and 4.8 W, respectively.

**Electrical boundary.** This is an unrouted mechanical and thermal fixture
with representative pads. The XT30 and C1 use the 48 V input bus. U2 uses
a separate 24 V motor net because [TI specifies a 35 V operating maximum
for the DRV8316C](https://www.ti.com/product/DRV8316C). Conversion circuitry,
motor compatibility and a complete netlist are outside this fixture.
Do not fabricate or energize it.

`check_pcb_creepage` compares conservative rotated pad bounds for power
and reference nets sharing copper. Through-holes participate on every
layer. The fixture checks 54 pairs. The limiting pair is J2, where 5 mm
pitch minus two 1 mm radii leaves 3.0 mm. This screen omits routed tracks,
zones and the physical insulation path. Require a nonzero pair count and
review the actual PCB separately.

The routes use `pcb.vin` and `pcb.jst`. The loader finds the nearest board
edge for each port and uses its outward normal for the lead tangent. The
harness builder lifts the anchors clear of solids, tests a direct path,
then uses voxel A* and path simplification around
obstacles when needed. It smooths the centreline and checks sampled Menger
radii and sheath clearance. Parallel-transport frames sweep the wire mesh.
Review `wire.power_bus.sheath` and the cut list together. A 16 AWG lead
requires 12 mm radius even though the project floor is 8 mm for the
22 AWG CAN lead. Each route represents one conductor. Check the returns,
pairing and strain relief separately.

## 3. Inverse design, stress-graded TPMS and STEP recovery

### Bounded search

`solve_parametric_design` takes parameter bounds, a configuration and a
callback that evaluates a candidate. The callback owns the actual geometry,
cost model and physical checks. Keep the same ordered set of constraint
names and codes on every evaluation. A nonnegative signed margin satisfies
a limit. Missing or nonfinite evidence must never count as a pass.

| Root parameter | Range in mm | Step in mm | Geometry to inspect |
| --- | --- | --- | --- |
| `housing_wall` | 3–6 | 0.5 | `cnc_housing.relief_floor` |
| `flange_t` | 4–6 | 0.5 | `stage.output_flange.top` and both gear planes |
| `bore_d` | 22.005–22.030 | 0.005 | `cnc_housing.bearing_bore` |
| `fin_h` | 5–12 | 0.5 | Twelve fins along the centre strip |
| `cover_wall` | 2–3.2 | 0.2 | Rim, insert thickness and lattice skin |

The solver evaluates the original baseline, snaps trial values to their
grids, screens seeded candidates and refines them using supplied gradients
or sampled differences. Feasibility takes precedence over objective value.
Objectives include mass, cost, safety factor and a weighted mass–safety
trade-off. The default budget is 80 evaluations. Inspect the history,
constraint margins and feasible Pareto frontier. `converged` means a
feasible candidate was evaluated within budget. Rebuild the proposed
values and verify them before accepting a source edit.

### Lattice generation

The solid `cover_rim` owns the four fastener bores and two vents. A separate
24 × 20 mm insert occupies its window. This separation matters because the
declaration path samples the target's bounding box and replaces its mesh.
The gyroid uses an 8 mm cell, 0.30–0.60 density and a 2.4 mm default skin.

The geometry API also accepts Schwarz P and Diamond fields, a clipping BVH
and normalized stress samples. Inverse-distance weighting grades local sheet
thickness. The declaration path seeds the centre, corners and cylindrical
faces with proxy stresses. Supply actual FEA samples to the geometry API
for load-specific grading. Marching tetrahedra extracts a welded mesh.
Check the measured solid fraction, minimum strut estimate, boundary edge
count and manifold flag at the chosen resolution.

### Recovering an editable model

`decompile_step_file` imports STEP, inspects features and emits editable
source, bounds, recognized feature count and warnings. Review inferred
stock, repeated diameters, bore axes, pocket depths, bosses and fillets.
A bare feature report can lack stock bounds. Supply them explicitly or
retain the estimate warning. Reparse and rebuild the emitted source, then
compare the bounds and critical features to the original. Recognition
cannot recover the designer's constraints or prove manufacturing intent.

## 4. Modules, standard hardware, offline packs and sketches

```parts
use "std/nema17" as stepper, length: 40 mm, at: (0, 26 mm, -40 mm)
use "./gear-stage.parts" as stage, plate_t: flange_t, at: (0, 26 mm, 3 mm)
use pack "diymapper/core@1.0"
use "diymapper/core/din912-m3" as bolt_sw, size: M3, length: 12 mm, at: (-15.5 mm, 10.5 mm, -5 mm)
```

File imports resolve relative to the declaring module. Override dimensions
must match the child's units. The resolver applies XYZ rotations before
translation and qualifies child parameters, purchases and faces, including
`stage.plate_t`, `stage.bearing` and `stage.output_flange.top`. The child keeps
its own source lines. Duplicate aliases and recursive imports are errors.

The standard catalog exposes `std/nema17`, `std/nema23`, `std/2020-extrusion`,
`std/mgn12h`, `std/din912`, `std/heatset-m3`, `std/heatset-m4`, `std/608-2rs`,
`std/6804-2rs`, `std/gt2-pulley`, `std/usb-c`, `std/xt30` and `std/xt60`.
Motors and extrusion take `length`. The rail also accepts `rail_length`.
DIN 912 takes `size` and `length`. Use `size: M4` explicitly for M4 screws.
The other models have fixed dimensions.

The [offline manifest](../packs/diymapper-core/pack.toml) contains seven
items. A [project-relative link](../samples/rover-actuator/packs/diymapper/core@1.0.pack.toml)
puts it on the resolver search path. Preserve the link when copying the
sample or replace it with the identical manifest bytes. The
[lockfile](../samples/rover-actuator/parts.lock) pins FNV-1a over the entire
file, including whitespace. A stale digest raises `#STALE!`. Item SHA-256
values, mass and tolerance are catalog annotations. The parser consumes
name, SKU, model and optional unit cost. Geometry and mass come from the
standard model. No network lookup is required.

The `mount_ear` sketch has a fixed origin, horizontal base, parallel opposite
sides and a perpendicular corner. Two 10 mm distances put the hole centre
at (8, 6) in a 16 × 12 mm rectangle. The radius is 1.7 mm. Levenberg–Marquardt
minimizes residuals, Jacobi SVD estimates free degrees of freedom and
pivoted QR identifies conflicting constraints. Inspect status and residuals
before converting closed loops to a profile. Solving a sketch alone adds
no material to the assembly.

## CLI and MCP contract

Run from the repository root so the assembly keeps its source path. These
commands use the existing inspection and proof interfaces. Exit status 0
means success, 1 means a failed check and 2 means invalid input or usage.

```sh
model=samples/rover-actuator/rover-actuator.parts
parts inspect "$model" cnc_housing.bearing_bore --json
parts notes "$model" --json
parts check "$model" --param flange_t=6 --json
parts cnc "$model" --mode 3axis --material al6061 --tool-d 3 --json
parts try "$model" --thermal --json
parts bom "$model" --format csv
```

The following table defines the **v3 command targets**. Check `parts --help`
and `tools/list` for availability in a particular build. During integration
the domain functions below are callable independently of the CLI dispatcher.

| Command target | Domain entry point | Evidence to retain |
| --- | --- | --- |
| `parts cam <file.parts> --json` | `parts_fab::plan_cnc_cam` | Operations, stock, verification, time and setup sheet |
| `parts board <file.kicad_pcb> --json` | `parts_geom::parse_kicad_pcb`, `check_pcb_creepage` | Outline, mounting holes, ports, heat sources, checked pairs and violations |
| `parts harness <file.parts> --json` | `parts_lang::evaluate_doc_harness` | Endpoints, per-wire bend and clearance, cut list |
| `parts solve <file.parts> --json` | `parts_sim::solve_parametric_design` | Baseline, history, best parameters and Pareto frontier |
| `parts decompile <file.step> --json` | `parts_lang::decompile_step_file` | Editable source, bounds, feature count and warnings |

`parts cnc` evaluates machining accessibility and fits. Toolpath planning
belongs to `parts cam`. Likewise `parts optimize` handles topology, while
`parts solve` searches declared parameters. Parsing a `must` statement
records the requirement. Require the corresponding report before marking
it satisfied.

### MCP over stdio

Run `parts mcp`. Send one JSON-RPC 2.0 object per line. Wait for the
initialization response before sending the initialized notification.
Enumerate tools and validate each argument against its advertised
`inputSchema`. Parameter overrides are numeric values in model units.

```jsonl
{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"rover-review","version":"1"}}}
{"jsonrpc":"2.0","method":"notifications/initialized"}
{"jsonrpc":"2.0","id":2,"method":"tools/list"}
{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"parts_inspect","arguments":{"file":"samples/rover-actuator/rover-actuator.parts","face":"cnc_housing.bearing_bore"}}}
{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"parts_check","arguments":{"file":"samples/rover-actuator/rover-actuator.parts","params":{"flange_t":6}}}}
```

The baseline dispatch table has twelve tools. Review uses `parts_inspect`,
`parts_render`, `parts_measure`, `parts_diff` and `parts_notes`. Proof and
analysis use `parts_check`, `parts_try`, `parts_multiphysics`,
`parts_optimize` and `parts_cnc`. Drawings and sheet metal use
`parts_drawing` and `parts_unfold`. Use `parts_check` for the integrated
creepage, bend and sketch diagnostics. The server's
[tool definitions and dispatcher](../crates/parts-cli/src/mcp.rs) are the
authority for additional tools. A client must not infer tool names by
prefixing a CLI verb.

## Rover acceptance checks

- Resolve the project with its lockfile. Inspect the 608 bearing in the
  imported stage, four pack screws, three review pins and two swept wires.
  Change each root parameter at both limits. Check the named dimensions
  as well as mesh closure.
- Expect three ports, four drills, two thermal sites and a minimum pad
  spacing of 3.0 mm. The built-in fallback fixture has different pad
  spacing. Parse the file directly to verify provenance.
- Expect a single closed ear profile with one hole, rank 11 of 11 and
  zero free degrees of freedom. Confirm both conductor radii independently.
- Keep manufacturing failures visible. With the specified 8 mm vise jaws
  and 2 mm XY stock margin, the default single-setup replay detected
  clamp intersections despite a gouge-free result. **Do not run this
  program.** Review workholding and replay each operation again.
- The default PETG coupon cannot qualify the machined seat or PA12-CF
  cover. The review mesh reports three intersections at the pilot, seat
  and journal. Re-tessellating those interfaces together at 0.0005 mm
  chord tolerance cleared the three mesh hits. Measure the fit separately.
  Gear cutter access, loose connectors and insertion order remain open.
  The sample models the carrier and spur set only. A complete reducer
  also needs a reaction member, shaft coupling, retention and load validation.

Run the domain regressions independently of the desktop.

```sh
cargo test -p parts-lang --test v30_lang_oracle
cargo test -p parts-geom --test ecad_harness_oracle --test tpms_sketch_oracle
cargo test -p parts-fab --test cam_oracle
cargo test -p parts-sim --test solve_and_milling_oracle
```
