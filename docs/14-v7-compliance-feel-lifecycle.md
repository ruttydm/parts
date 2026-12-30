# Real-World Craft, Compliance & Product Lifecycle Suite · v7.0.0

M13 connects ten engineering engines to a common product review. Start with
the [Field Synth](../samples/field-synth/field-synth.parts), a two-hand
sequencer. Set `key_pitch` to 14 mm and `knob_dia` to 18 mm. The web between
adjacent 12 mm key openings and the air gap between adjacent knobs on 20 mm
centres both fall to **2 mm**. They have different consequences. One limits
machining and stiffness. The other limits finger access. A clash check alone
cannot tell you whether the controls feel good.

## Field Synth review

The player looks toward +Y. The lower skin is at Z = 0, the PCB underside
at 8.6 mm and the bead-blasted plate at 14.2–16.8 mm. The dark lens sits
flush with 0.2 mm lateral clearance. The eight ivory keys share their pitch
with the switch envelopes and the openings. The two orange transport keys
stay fixed. Each anodized encoder has a stepped crown, a white index stripe
and a separate knurled band approximated by a 36-tooth sheet profile.
The profile module is `knob_dia / 38`, so the outside diameter follows the
slider.

Run from the repository root with the CLI on PATH.

```sh
dir=samples/field-synth
model="$dir/field-synth.parts"
parts check "$model" --json
parts inspect "$model" --json
parts board "$model" --min-creepage 3.0 --json
parts test "$dir/field-synth.parttest" --json
```

The nominal assembly measures **168 × 78 × 20 mm** including the feet and
encoder marks. `parts_lang::build_scene_for_doc` returned **101 closed bodies**,
61,188 vertices and **240.22209 g** of modeled mass. `parts_proof::evaluate`
returned 10 passes, zero warnings, zero failures and zero clashes. The
minimum machined wall was 1.10 mm and the print-wall screen measured
2.05 mm. All three pins matched exactly one face each. The retention check
counted one purchased assembly, the PCB. For the four modeled screw stacks,
the default 6.35 mm driver shaft has (7 − 6.35)/2 = 0.325 mm nominal radial
clearance. Check the full tool envelope and tolerances separately.

* **Front.** Four 5.2 mm milled ports on 7 mm centres leave 1.8 mm webs.
  The sheet mask underneath sets the clear width and retains 2 mm of web
  at the 5 mm endpoint. The 2.0–5.0 mm range stays below the
  model's Ø12 mm finger. Evaluate every other opening and the actual hazard
  locations separately. The [camera and pins](../samples/field-synth/field-synth.view.toml)
  reference `top_plate.top`, `top_oled_glass.top` and `battery_door.bottom`.
  Look up each path exactly in the inspection face list. The open review
  status records outstanding human decisions.
* **Back.** The floor, variable-thickness rail, hatch lip and bosses are
  sections of one intended PC-FR molding. Underside Ø8 mm entries lead to
  Ø7 mm wells around Ø5.5 mm socket heads. The M3×8 shanks pass through
  the board and insulated shoulders into recessed inserts. Verify the
  driver stroke, insert retention and wet isolation with physical samples.
* **Service.** Release two captive screws and lower the door. Disconnect J3
  beside the pouch, then lift the 72 × 40 × 5.4 mm pack out along −Z through
  the 82 × 44 mm opening. The pack ends at Z = 7.8 mm, leaving 0.8 mm to
  the board. The 1,800 mAh capacity is a design input. Qualify swelling,
  protection, pull tab and lead routing with the selected cell. The CAD
  omits threads, the harness and switch internals.
* **Electrical.** The [KiCad fixture](../samples/field-synth/synth-mainboard.kicad_pcb)
  uses a 156 × 66 × 1.6 mm FR-4 board. H1–H4 sit at (±73, ±28) mm in
  assembly coordinates. J1 and J2 represent USB-C and stereo audio. J3 is
  on the back copper. U1 and U2 represent the MCU and DAC. The check pairs
  supply nets named VBUS or VBAT with reference pads on shared layers.
  J3 sets the minimum across seven pairs at 5.0 − 1.6 = 3.4 mm. Grouped
  pads and component envelopes are mechanical fixtures. Complete the land
  patterns, routing, connector openings and electrical design review before
  fabrication.

The [48-case suite](../samples/field-synth/field-synth.parttest) crosses all
16 combinations of slider endpoints with −10, 20 and 50 °C. It exercises
the wall limit, mass ceiling and proof checks including interference and
pad spacing. All 48 cases passed via `parts_proof::run_parttest`. The lowest
reported print-wall value was 1.776285 mm and the mass range was
235.08804–249.30171 g. A separate sweep varied one slider at a time,
including the 5.0 mm vent endpoint beyond the last regular 4.8 mm step.
All 34 settings retained the envelope, closed bodies and three unique
pin targets, with no failed checks. These sweeps cover the corners and
individual axes, leaving intermediate combinations untested.

The [testbench](../crates/parts-proof/src/testbench.rs) measures
mass before perturbing the four length parameters by `1 + α(T − 20 °C)`
using the default PETG profile. Literal dimensions stay fixed. This is a
geometric regression test. It cannot resolve differential expansion, cell
swelling or heat flow. The [density lookup](../crates/parts-lang/src/eval/material.rs)
uses 1.27 g/cm³ for unmatched labels such as PC-FR, PBT, tempered glass and
NMC-811 pouch. Use weighed components for grip, shipping and carbon decisions.

## Interfaces and release boundary

**Wave 3A** provides Rust APIs, the diagnostic vocabulary and render modes.
The sample uses `parts 3` geometry. It has no M13 declarations and its base
checks do not run the ten engines. For documents that carry optional blocks,
inspect `parts_lang::parse_v7_declarations(source).errors` before binding
[the declarations](../crates/parts-lang/src/v7_dsl.rs) to solver inputs.

**Wave 3B** completes command dispatch, declaration binding and MCP exposure.
The release target is **11 new CLI verbs** and **44 MCP tools** (34 existing
plus 10 new). The verb column below describes that integration contract.
Use `parts --help` and the [stdio server](../crates/parts-cli/src/mcp.rs)
JSON-RPC `tools/list` response to discover the actual build. The two lifecycle
verbs share a module. Do not infer server tool names or argument schemas
from CLI spelling.

| CLI verb | Rust module | Public call and input |
|---|---|---|
| `comply` | [parts_proof::comply](../crates/parts-proof/src/comply/mod.rs) | `audit_compliance(doc, mesh, &ComplianceSpec)` |
| `feel` | [parts_sim::feel](../crates/parts-sim/src/feel/mod.rs) | `analyze_tactile_and_sound(doc, mesh, &FeelSpec)` |
| `ergo` | [parts_proof::ergo](../crates/parts-proof/src/ergo/mod.rs) | `audit_ergo_and_tools(doc, mesh, &ErgoSpec)` |
| `env` | [parts_proof::env_audit](../crates/parts-proof/src/env_audit/mod.rs) | `audit_environment(doc, mesh, &EnvAuditSpec)` |
| `pack` | [parts_fab::packaging](../crates/parts-fab/src/packaging/mod.rs) | `compile_packaging(doc, mesh, &PackagingSpec)` |
| `metal-fab` | [parts_fab::metal_fab](../crates/parts-fab/src/metal_fab/mod.rs) | `analyze_metal_fab(doc, mesh, &MetalFabSpec)` |
| `linkage` | [parts_sim::linkage](../crates/parts-sim/src/linkage/mod.rs) | `synthesize_burmester(&[Pose], SynthesisOptions)`, `synthesize_flexure(FlexureSpec)` |
| `repair` | [parts_proof::lifecycle](../crates/parts-proof/src/lifecycle/mod.rs) | `analyze_repairability(doc, mesh, &RepairSpec)` |
| `lca` | [parts_proof::lifecycle](../crates/parts-proof/src/lifecycle/mod.rs) | `analyze_carbon_lca(doc, mesh, &LcaSpec)` |
| `meta` | [parts_geom::metamaterial](../crates/parts-geom/src/metamaterial/mod.rs) | `generate_auxetic_pad(&AuxeticSpec)`, `generate_phononic_muffler(&PhononicSpec)`, `generate_thermal_lattice(&ThermalLatticeSpec)` |
| `clone` | [parts_geom::clone_repair](../crates/parts-geom/src/clone_repair/mod.rs) | `clone_and_repair_file(&Path, &CloneRepairSpec)`, or `clone_and_repair_mesh` / `clone_and_repair_points` |

Here `doc` and `mesh` denote `&PartDoc` and `&SceneMesh` for the same
unexploded revision. Rebuild both after changing design parameters. For
the three [RenderMode](../crates/parts-view/src/lib.rs) overlays, keep the
report's `vertex_risk_01` in mesh vertex order. `SafetyCompliance` uses
compliance risk, `EnvCorrosion` uses environmental risk and `MetalFabRisk`
uses metal-process risk. Their [renderer IDs](../crates/parts-view/src/geometry.rs)
are 18, 19 and 20. A colour is a normalized indicator. Read physical values
and unknowns from the corresponding report.

## The ten models

### 1. Compliance and accessible hazards

Declare guard planes, inward directions and hazard witness points for the
IEC 62368-style probe. The [probe search](../crates/parts-proof/src/comply/probe.rs)
checks a Ø12 × 80 mm articulated finger with 30, 30 and 14 mm centreline
segments and a 6 mm tip radius. It searches two coplanar bends, solves
insertion along the aperture normal and rejects collisions with shields.
Closing sweeps through the 4–25 mm gap band trigger pinch review. For
EN 71-style small-part review, the actual [fixture](../crates/parts-proof/src/comply/choke.rs)
uses a metric approximation of the 16 CFR 1501.4 sloping cylinder, Ø31.7 mm.
Only sampled orientations have been tested.

Touch limits interpolate in log thermal effusivity, `e = √(kρcₚ)`, for the
declared contact duration. Supply traceable UL94 V-0, RoHS and food-contact
declarations as applicable. The oracle explicitly rejects bare `PC-FR` as
proof of V-0. Confirm resin grade, colour and rated thickness.

### 2. Force, travel and sound

The [Timoshenko-style shallow dome](../crates/parts-sim/src/feel/tactile.rs)
uses normalized stroke `u = x/t` and rise `h = H/t`.

```text
F = E t³ / [R² (1 − ν²)] · u · [C₁(h − u)(h − u/2) + C₂]
u± = h ± √[(h² − 2 C₂/C₁)/3]
snap ratio = (peak − valley) / peak
```

`compile_force_travel` inserts real turning points into the sampled curve.
The final 5% stop sample contributes to total travel and is excluded from
the actuation peak. Cantilevers use tip stiffness 3EI/L³. Detent ramps reverse
friction on return. Loop area in N·mm gives mJ. The [modal preview](../crates/parts-sim/src/feel/acoustics.rs)
extends ten cantilever modes to twelve, omits frequencies at or above Nyquist
and encodes mono 44.1 kHz PCM16 WAV. Inspect T60 and spectral centroid for
relative comparisons. Calibrate loudness and click force on physical switches.

### 3. Hand fit and tool access

The [ANSUR II design cases](../crates/parts-proof/src/ergo/anthropometry.rs)
use length × breadth of 165 × 72, 184 × 84 and 206 × 97 mm for P5 female,
P50 and P95 male. Check the planar thumb target from each hand's grip.
The cylindrical grip proxy cannot establish two-hand fit from a 78 mm
overall width. Wrist moment is mass in kg times 9.80665 times horizontal
offset in metres. Screening limits are 0.85 N·m continuous and 1.8 N·m
intermittent. The [tool audit](../crates/parts-proof/src/ergo/tools.rs)
looks for a continuous 60° DIN 911 stroke including sectors across 0°,
checks lift and driver insertion and samples soldering iron inclinations
from 35° through 55° in 2° steps. Inspect blockers and discovered sites.

### 4. Corrosion, chemicals and UV

The MIL-STD-889-style [galvanic screen](../crates/parts-proof/src/env_audit/galvanic.rs)
pairs surfaces within 0.6 mm or explicitly bolted parts. It compares
anodic-index differences with 0.15 V marine, 0.25 V outdoor humid or
0.50 V indoor. The score is `ΔV / limit × √max(1, cathode area / anode area)`.
A large cathode can raise a warning below the voltage limit. Declare electrical
isolation or anodizing only where the actual interface supports it. A washer
name alone supplies no evidence. Polymer compatibility is qualitative for
unstressed stock. Apply a qualified barrier to its specific exposure.

### 5. Packaging and distribution

`compile_packaging` produces a single-depth nest, foam DXF, carton DXF,
impact cases and pallet plans. [Foam stress](../crates/parts-fab/src/packaging/ista3a.rs)
passes through elastic, plateau and densification regimes. Integrate the
reaction over compression with damping and compare absorbed work with
`mg(drop height + compression)`. The ISTA-3A-inspired schedule treats a
corner, three edges and six faces as independent impacts, with effective
areas of 60%, 80% and 100%. Gross mass selects height. Supported product
mass drives inertia. Measure loaded area before choosing an EVA gauge.

`compile_fefco` emits FEFCO 0201 or 0427 blanks in B or E flute with
`CUT` and `CREASE` entities. `plan_pallet` searches mixed orthogonal rows
on Euro and US GMA decks. A plan that reaches the area bound proves the
layer count optimal for that footprint. Other layouts may improve a result
below the bound.

### 6. Metal manufacture

[Chvorinov cooling](../crates/parts-fab/src/metal_fab/casting.rs) uses
`t = B(V/A)ⁿ` with exposed cooling area and preset exponent 2. Compare the
local hot section with the proposed riser's modulus and freeze time.
For straight seams in a free plate, effective heat per length is `ηVI/v`.
The inherent-strain model compares ordered passes at equal heat, without
fixture or phase-change effects. The LPBF screen compares predicted free-edge
curl with layer thickness and checks the signed recoater direction. A voxel
escape search separates sealed powder from cavities whose drains are too
narrow. Repeat at finer `voxel_mm` near the threshold.

### 7. Linkages and flexures

Each `Pose` is (x mm, y mm, angle rad). [Burmester synthesis](../crates/parts-sim/src/linkage/burmester.rs)
pairs revolute dyads whose moving pivots lie on circles through the three
or four transformed positions. Three poses leave two free coordinates.
For four, the concyclicity determinant along a search line reduces to at
most a cubic. The precision conditions are exact within floating-point
accuracy. The search is finite, so an empty result cannot prove infeasibility.
Check branch consistency, Grashof class, forward residuals and transmission
over the full stroke before calling `emit_linkage_parts`.

[Flexure sizing](../crates/parts-sim/src/linkage/flexure.rs) inverts stiffness
for section thickness and searches for the shortest feasible length. A
parallel stage uses `24EI/L³` and a Howell pseudo-rigid-body model (PRBM)
with effective length 0.8517 L. Circular notch, cross-axis and cartwheel
hinges use separate rotary laws. Inspect peak stress, fatigue safety factor
and parasitic motion before `emit_flexure_parts`. The model limits stage travel
to L/5 and rotary travel to 15°.

### 8. Right to repair and embodied carbon

Set `RepairSpec.targets` to the wear items, declare fixed structure and
associate fasteners with the parts they retain through `fastens`. The
[planner](../crates/parts-proof/src/lifecycle/graph.rs) sweeps each bounding
box along six axes and tests candidate blockers against triangle bounds.
Dijkstra search charges shared removals once. Only the selected paths form
the disassembly DAG. The 10-point proxy allocates 3 points for depth,
2 for hardware, 2 for tools and 3 for intact access. Review the steps,
seconds and spares alongside the score. For the synth, reconcile the split
solids with purchased hardware and specify the door fasteners explicitly.

The ISO 14040-oriented [cradle-to-gate inventory](../crates/parts-proof/src/lifecycle/lca.rs)
combines stock, process energy, electricity mix and freight on finished mass.
The [scenario factors](../crates/parts-proof/src/lifecycle/factors.rs) use kg
for bulk material, cm² for FR-4 and kWh for battery capacity. Obtain nominal
voltage before converting mAh to energy. Review missing inputs, scrap credits
and per-part contributions. The boundary excludes use and end-of-life credits.

### 9. Engineered metamaterials

For a compliant pad, compare `nu_xy = −εy/εx` from periodic frame elements
with the analytical values for a re-entrant honeycomb or anti-tetrachiral
hubs. For a duct, `PhononicReport::sample` evaluates the periodic transfer
matrix. Absolute half-trace above one indicates a stop band. Read finite
transmission loss separately for Bragg or Helmholtz designs. This assumes
lossless plane waves and rigid walls. For directional heat flow, a [periodic
conduction network](../crates/parts-geom/src/metamaterial/thermal_lattice.rs)
uses solid conductance proportional to area over length and adiabatic pores.
Compare the rotated conductivity tensor and relative density for fin-strut,
gyroid and Schwarz P cells at the same solid conductivity.

### 10. Broken-part reconstruction

Supply a millimetre PLY, XYZ, CSV or STL scan, mesh or point slice. The
[alignment stage](../crates/parts-geom/src/clone_repair/ingest.rs) estimates
the principal plane. Capture the perimeter and bore walls, and supply
`thickness_mm` for flat input. The supported shapes are single planar
extrusions. Recover a spur gear with a shaft bore and one to five missing
teeth from periodicity, or mirror the surviving portion of a symmetric
bracket. Inspect the inferred fracture and verify the replacement's
`mesh` and editable `parts_source`. Optional reinforcement changes a hub
or neck section. A larger hub earns no credit for tooth-root strength.

## Diagnostic reference

The [DiagnosticCode enum and as_str mapping](../crates/parts-proof/src/lib.rs)
grow from 34 to **53** entries. These 19 are new. Domain reports can also
return existing codes, invalid-input errors or module-local strings.
Check the typed results, enabled checks and diagnostics before accepting
a result. An empty list of discovered tools or hazards warrants inspection.

| Code | Finding | Review action |
|---|---|---|
| `#FINGER_PROBE!` | Articulated probe reaches a hazard | Check the witness point and add a baffle or narrow the opening. |
| `#PINCH!` | Gap closes through the danger band | Inspect the sweep and guard the moving interface. |
| `#CHOKE!` | Detachable part fits the fixture | Review retention and accessibility after abuse. |
| `#BURN_RISK!` | Reachable surface exceeds its touch limit | Verify contact time, material and surface temperature. |
| `#COMPLIANCE!` | Required declaration fails or lacks evidence | Review grade, concentration and process records. |
| `#FEEL!` | Invalid mechanism, sound input or missed tactile target | Check peak, travel, snap ratio, class and material. |
| `#WRENCH_SWING!` | Continuous hex-key stroke is too short | Inspect the obstacle at the end of the widest arc. |
| `#TOOL_ACCESS!` | Insertion, solder approach or hand envelope fails | Review shaft, handle, tip and thumb clearances. |
| `#ERGO_TORQUE!` | Wrist moment exceeds duty limit | Move the grip or redistribute mass. |
| `#GALVANIC!` | Potential or area-weighted risk requires review | Check conductor pair, environment and isolation. |
| `#CHEM!` | Polymer and chemical exposure need review | Check grade, stress, concentration and barrier. |
| `#UV_DEGRADE!` | Outdoor exposure threatens the polymer | Verify stabilized stock or protective finish. |
| `#PACK_SHOCK!` | Cushion densifies or exceeds fragility limit | Recheck dynamic curve, supported area and thickness. |
| `#HOTSPOT!` | Late-freezing section needs feeding | Inspect local modulus and riser placement. |
| `#WELD_WARP!` | Predicted distortion exceeds tolerance | Compare balanced and backstep runs at equal heat. |
| `#RECOATER!` | Raised edge faces the blade | Review yaw, layer height and anchor spacing. |
| `#POWDER_TRAP!` | No adequate powder escape path | Open a drain and refine the voxel grid. |
| `#BINDING!` | Incomplete rotation or transmission margin below 40° | Check branch, toggle and pivot spacing. |
| `#REPAIR_SCORE!` | Repair score misses the selected minimum | Inspect depth, tool changes and destructive operations. |

## Measured verification

The nine M13 oracle binaries passed **72 tests**. These measurements belong
to the linked deterministic fixtures. They do not measure a built Field
Synth. Values below are rounded from the test output or checked directly
by assertions. To reproduce a row, run the matching integration test, for
example `cargo test -p parts-sim --test feel_oracle -- --nocapture`.

| Fixture | Tests | Verified result |
|---|---:|---|
| [comply_env](../crates/parts-proof/tests/comply_env_oracle.rs) | 11 | A 14 mm slot exposed the 240 V witness 40 mm away. A 6 mm slot or a shield at 15 mm blocked it. At 58 °C for 1 s, aluminum failed and PETG passed. Aluminum against copper and carbon fibre gave 0.55 and 1.15 V at area ratio 880/240. |
| [feel](../crates/parts-sim/tests/feel_oracle.rs) | 7 | H/t = 2 produced a 2.465016854 N peak, 1.410291511 N valley, 0.427877538 snap ratio and 0.071010205 mm pre-travel. Independent PCM analysis recovered 440, 1,200 and 2,800 Hz. |
| [ergo](../crates/parts-proof/tests/ergo_oracle.rs) | 11 | The channel opened from 32° to 100° of swing. Iron access changed from 0 to 8 of 11 directions. Wrist loads were 0.0980665 and 1.2748646 N·m. |
| [packaging](../crates/parts-fab/tests/packaging_oracle.rs) | 7 | 1.2 kg from 760 mm on 5,000 mm² of EVA33 produced 2,659.002114 g at 5 mm and 33.470620 g at 39 mm. The 200 × 150 × 120 mm B-flute blanks had 38 cuts / 12 creases (0201) and 76 / 16 (0427). Euro and GMA loads reached 416 and 520 units. |
| [metal_fab](../crates/parts-fab/tests/metal_fab_oracle.rs) | 6 | A356 sand casting froze in 2.016820 s at the web, 10.980465 s at the boss and 15.811870 s at the riser. At 96 kJ, sequential, balanced and backstep warp were 1.591754, 0.795877 and 0.397939 mm. The 2.9 mm drain trapped powder and 3.0 mm cleared it. |
| [linkage](../crates/parts-sim/tests/linkage_oracle.rs) | 7 | Worst three/four-pose position errors were 1.24345 × 10⁻¹⁴ and 9.38112 × 10⁻¹⁴ mm. Four-pose angular error reached 1.15811 × 10⁻¹³°. The 4 mm PA12 stage gave 1 N/mm and 9 MPa peak stress. |
| [lifecycle](../crates/parts-proof/tests/lifecycle_oracle.rs) | 6 | Bolted access scored 8.9 in 42 s. Two bonded barriers scored 3.3 in 185 s. At 80% recycled aluminum the bracket fell from 6.632550 to 1.825457 kg CO₂e, a 72.4773% reduction. |
| [metamaterial](../crates/parts-geom/tests/metamaterial_oracle.rs) | 7 | At −25° the honeycomb gave νxy = −0.7278433. The single-lane Bragg gap was 1,249.722–2,189.424 Hz with 37.3575 dB loss at 1,800 Hz. Fin-strut conductivity was 32.32975 along X and 2.61640 W/(m·K) along Y. |
| [clone_repair](../crates/parts-geom/tests/clone_repair_oracle.rs) | 10 | With ±0.05 mm jitter, reconstruction found 24 teeth, module 2 mm, 48 mm pitch diameter, 9.988033 mm bore and four lost teeth over 60.000004°. The mirrored bracket restored two Ø6 mm holes on 60 mm centres. |

## Qualification before release

1. Preserve revision, units, declared hazards, tolerances, material certificates
   and report inputs. Have an accredited laboratory such as UL or TÜV review
   applicable standards, physical probes, heat, flammability and fault tests.
2. Check P5–P95 reach and fatigue with users. Measure force and return travel,
   record sound under controlled conditions and repeat the battery swap on
   production hardware. Inspect worn insulation after repeated service.
3. Validate foam curves, environmental compatibility, casting and weld
   constants, flexure endurance, printed lattices and replacement strength
   with physical material coupons. Run conditioning, shaker and drop rigs for
   the applicable ISTA-3A package and distribution cycle.
4. For an ISO 14040 study, document the functional unit, boundary, allocation,
   uncertainty and supplier inventory. Use independently verified environmental
   product declarations (EPDs) and the required review process for public
   claims. The scenario totals here are screening estimates.
