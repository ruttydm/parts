# PartsBench-1000

**1,050 cases passed** in the Parts 4.0.0 debug test binary. The suite builds
1,000 parametric designs twice, runs seven deeper checks on 72 of those designs,
and challenges 21 diagnostics with 50 intentionally broken inputs.

| Gate | Result | Rate | Elapsed |
|---|---:|---:|---:|
| Create and edit | 1,000/1,000 designs | 100% | 16.950 s |
| Watertight meshes with positive volume and mass | 2,000/2,000 builds | 100% | Included above |
| Semantic face paths retained across edits | 104,100/104,100 | 100% | Included above |
| Deep verification | 72/72 designs | 100% | 8.382 s |
| Expected defect caught | 50/50 cases | 100% | 0.320 s |

**Measured on 2026-12-29** with Linux, AMD Ryzen 5 3600, Rust 1.100.1, the
unoptimized test profile and the default parallel test harness. One run took
**16.95 s** for all three tests and **18.036 s** wall time including Cargo
with dependencies already built. The tests overlap, so their times do not add
up to wall time. A second run with `--test-threads=1` passed in **24.38 s**
(24.507 s including Cargo). Both runs were below the 45 s test target.

## Reproduce

From the repository root, run

```sh
CARGO_INCREMENTAL=0 cargo fmt --all -- --check
CARGO_INCREMENTAL=0 cargo clippy -p parts-cli --test partsbench_1000 -- -D warnings
CARGO_INCREMENTAL=0 cargo test -p parts-cli --test partsbench_1000 -- --nocapture
```

[The integration test](../../crates/parts-cli/tests/partsbench_1000/main.rs)
runs in the workspace suite with no ignored tests, downloads or external CAD
tools. The three range tests use temporary files to exercise the CLI and
verify that rejected edits leave the source unchanged.

## Create and edit

[The generator](../../crates/parts-cli/tests/partsbench_1000/corpus.rs) crosses
ten sizes with five feature configurations in each family. For zero-based case
index `i`, the size is `i % 10` and the configuration is `i / 10` using
integer division. Distinct source text is required globally. Each family also
requires 50 different combinations of component dimensions and volumes.
These are variations of 20 engineering templates. Examples include a paired
involute sun and planet, a reduced-section flexure, a revolved spindle with a
thread land, a folded U-channel, a hollow drafted cap, a stress-graded gyroid,
a NEMA 17 mount and a tray with the built-in KiCad FOC board.

Each row counts designs. Both builds must pass before the test prints a row.
Mean milliseconds cover the complete create, edit and verification cycle.

| Category | Count | Compile Pass | Watertight | Edit Survival | Mean ms |
|---|---:|---:|---:|---:|---:|
| Structural brackets and gussets | 50 | 50 | 50 | 50 | 6.274 |
| Bearing blocks | 50 | 50 | 50 | 50 | 6.815 |
| Sensor enclosures | 50 | 50 | 50 | 50 | 2.301 |
| Planetary gears | 50 | 50 | 50 | 50 | 89.950 |
| Living hinges | 50 | 50 | 50 | 50 | 2.033 |
| Milled housings | 50 | 50 | 50 | 50 | 4.258 |
| Swarf shrouds | 50 | 50 | 50 | 50 | 1.346 |
| Turned spindles | 50 | 50 | 50 | 50 | 15.271 |
| Folded sheet channels | 50 | 50 | 50 | 50 | 13.906 |
| Drafted covers | 50 | 50 | 50 | 50 | 7.792 |
| Graded gyroid frames | 50 | 50 | 50 | 50 | 16.022 |
| Helical springs | 50 | 50 | 50 | 50 | 78.662 |
| Actuator mounts | 50 | 50 | 50 | 50 | 31.552 |
| UAV pods | 50 | 50 | 50 | 50 | 13.670 |
| Forced-air heatsinks | 50 | 50 | 50 | 50 | 4.460 |
| Hall latch plates | 50 | 50 | 50 | 50 | 6.130 |
| KiCad assemblies | 50 | 50 | 50 | 50 | 11.573 |
| Routed harnesses | 50 | 50 | 50 | 50 | 21.410 |
| Optical and RF pods | 50 | 50 | 50 | 50 | 1.285 |
| Constrained jigs | 50 | 50 | 50 | 50 | 4.288 |
| **Total** | **1,000** | **1,000** | **1,000** | **1,000** | **16.950** |

1. Parse the generated source with `parse_parts` and `parse_v4_declarations`.
   Reject unit, reference and declaration errors. Build the scene and check
   constrained sketches for a fully solved closed profile.
2. Require finite positive component mass and volume, finite vertex positions
   and a nonempty watertight mesh. Weld rendering vertices per component on a
   0.001 mm grid. Skip triangles collapsed by welding. Every remaining edge
   must have exactly two uses in opposite directions, giving zero open and
   zero non-manifold edges.
3. Increase the declared working dimension `span` by 1 mm with
   `rewrite_param_in_source`. Reparse, rebuild and repeat the checks. Require
   growth above 0.01 mm on at least one axis of a matching component and
   preservation of every original semantic face path. Path counts sum the
   distinct names within each design. The score measures name persistence
   under these dimensional edits. It does not cover arbitrary feature deletion.

## Deep verification

[The cohort tests](../../crates/parts-cli/tests/partsbench_1000/deep.rs)
regenerate the selected sources independently. The 72 designs are already
included in the 1,000 above.

| Cohort | Passed | Elapsed |
|---|---:|---:|
| Mill, dexel and chatter | 10/10 | 0.201 s |
| Swarf and turning | 10/10 | 0.041 s |
| Mold and fill | 10/10 | 0.779 s |
| STEP and ICP | 10/10 | 1.355 s |
| Factory and spatial PR | 12/12 | 2.270 s |
| Physics and optimization | 12/12 | 3.314 s |
| Exact B-rep | 8/8 | 0.422 s |

- **Mill.** Ten housings undergo 3-axis machining and a 90° indexed setup.
  Check the metric program, spindle, motion, indexing and end commands, stock
  removal, dexel gouges and clamp clearance. The chatter screen uses rougher
  data from the actual plan and assumes 2 mm stickout beyond flute length.
  **All ten nominal 3 mm axial cuts triggered `#CHATTER!`.** At fixed RPM,
  all ten passed a second simulation at 80% of the predicted stability limit
  (0.448–0.449 mm). The score credits detection and a stable simulated cut.
  The emitted NC program remains unchanged and is unsuitable for direct use.
- **Swarf and turning.** Five lofted shrouds require rotary motion, cutting
  contacts, Haas G234 or Fanuc G43.4 and no holder collisions. Five stepped
  shafts require positive cycle time, G71 roughing and G76 for M16×2 threads.
- **Mold.** Ten square covers require a clean draft and wall audit, watertight
  core and cavity blocks and 100% ABS fill in the compiler and a second
  0.8 mm voxel simulation.
- **STEP and metrology.** Each bearing block goes through both AP214 and AP242
  in memory, universal import, bore recognition, feature decompilation and
  recompilation. Check bounds and the rebuilt 22.2 mm bore within 0.05 mm.
  Separately, register a seeded synthetic scan against the original mesh after
  a 0.01 rad rotation about Z, translation by (0.2, −0.1, 0.3) mm and 0.005 mm
  noise sigma. Worst ICP RMS was **0.017010 mm** across ten scans, below 0.05 mm.
- **Factory and review.** Three variants each of gussets, enclosures, milled
  housings and latches require strictly decreasing positive unit costs at
  quantities 1, 10, 100, 1,000 and 10,000 for both revisions. Check embedded
  data, geometry, byte count and canvas in each HTML bundle, and reject
  external URLs, script sources, links and fetch calls.
- **[Physics and optimization](../../crates/parts-cli/tests/partsbench_1000/physics.rs).**
  Two designs per exercise cover orthotropic H8 and modal frequency on latch
  plates, constrained mass and safety Pareto search on flexures, MNA power on
  routed harnesses, Featherstone ABA against equivalent rigid-body inertia
  on actuators, rotor FSI and FDTD sound propagation around UAV pods, and
  unobstructed optical and RF paths on sensor pods.
- **Exact B-rep.** On each of eight receiver blanks, independently check a
  cylindrical subtraction against analytical volume, open-top shell topology,
  three-edge variable-radius fillet tangency and a 3° draft against a 2° minimum.

## Adversarial gate

[The defect test](../../crates/parts-cli/tests/partsbench_1000/defects.rs)
requires the expected diagnostic for each input. A warning, unrelated error
or unexpected successful build cannot earn credit. Proof reports must fail
with the requested code at failure severity.

| Cases per class | Diagnostics | Caught |
|---:|---|---:|
| 3 | `#UNIT!`, `#REF!`, `#RANGE!`, `#SOLID!` | 12/12 |
| 3 | `#FIT!`, `#CAL!`, `#CLASH!`, `#WALL!` | 12/12 |
| 2 | `#OVERHANG!`, `#RETAIN!`, `#BEND!`, `#CREEPAGE!`, `#SKETCH!` | 10/10 |
| 2 | `#GOUGE!`, `#CLAMP!`, `#CHATTER!`, `#DRAFT!` | 8/8 |
| 2 | `#AMPACITY!`, `#RF_BLOCKED!`, `#FOV_CLIP!`, `#METROLOGY!` | 8/8 |
| | **21 classes, zero false passes** | **50/50** |

The suite measures compiler behavior on generated inputs. Physical checks use
models and synthetic observations. The scores do not certify manufacturing
readiness or estimate performance on unseen customer designs.
