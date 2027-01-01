<div align="center">

<img src="packaging/parts.svg" width="84" alt="parts" />

<h1>parts</h1>

<p><strong>A native desktop app for reviewing the mechanical parts your coding agent designs.</strong></p>

<p>
  <a href="https://github.com/ruttydm/parts/actions/workflows/ci.yml"><img src="https://github.com/ruttydm/parts/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI status" /></a>
  <br />
  <a href="rust-toolchain.toml"><img src="https://img.shields.io/badge/Rust-1.100.1%20%C2%B7%20Edition%202024-e07a5f?style=flat-square&logo=rust&logoColor=f4f1de&labelColor=111317" alt="Rust 1.100.1, Edition 2024" /></a>
  <a href="docs/02-architecture-and-crates.md"><img src="https://img.shields.io/badge/Geometry-B--Rep%20%2B%20NURBS-e07a5f?style=flat-square&labelColor=111317" alt="Geometry: B-Rep and NURBS" /></a>
  <a href="scripts/release-check.sh"><img src="https://img.shields.io/badge/Safety-%23!%5Bforbid(unsafe__code)%5D-e07a5f?style=flat-square&labelColor=111317" alt="forbid(unsafe_code)" /></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache--2.0-e07a5f?style=flat-square&labelColor=111317" alt="License: Apache-2.0" /></a>
  <a href="https://github.com/ruttydm/parts/stargazers"><img src="https://img.shields.io/github/stars/ruttydm/parts?style=flat-square&color=e07a5f&labelColor=111317" alt="GitHub stars" /></a>
</p>

<p>
  <a href="#how-it-works">How it works</a> ·
  <a href="#the-four-tabs">The four tabs</a> ·
  <a href="#beyond-the-bench">Beyond the bench</a> ·
  <a href="#deep-continuum--aerospace-physics-v80">Aerospace physics</a> ·
  <a href="#the-parts-file">The .parts file</a> ·
  <a href="#install--build">Install &amp; Build</a> ·
  <a href="#cli--mcp">CLI &amp; MCP</a> ·
  <a href="#architecture">Architecture</a>
</p>

<img src="docs/assets/22-field-synth-view-graphite.png" width="100%" alt="The View tab with a handheld synthesizer, its checks and its pins" />

<sub>v8.0.0 · The <a href="samples/field-synth/field-synth.parts">field synth</a>, 101 parts from one text file. All ten checks pass, and three notes still wait for a person.</sub>

</div>

<br />

Coding agents are good at text and bad at knowing whether a bearing will fit. `parts` gives them a text format for mechanical parts, and gives you a place to check the result.

Your agent edits `.parts` files with the tools it already has. You open the same file, look at the model, read the checks and leave notes. Then you export it for a printer or a machine shop. No chat panel, account or API key.

It is one Rust binary for Linux, macOS and Windows. The geometry kernel, checks, simulation, slicer and CAM are all in this repository.

## How it works

**1. Review.** The agent gets your pins, the failing checks with their line numbers, and the parameters it may change.

```sh
parts review bearing-block.parts
```

**2. Set.** It changes one value. `parts` leaves the rest of the file alone and runs the checks again.

```sh
parts set bearing-block.parts wall=6mm --check
```

```text
Updated bearing-block.parts:
  wall (L14): 5 -> 6 mm
  Check: PASS (0 fail) -> PASS (0 fail) · Mass: 52.9 g -> 55.1 g (+2.2 g)
```

**3. Look.** It renders what moved. The app follows the file, so your screen already shows the new shape.

```sh
parts render bearing-block.parts --changes -o changes.png
```

You can answer in the app. Click a face to pin a note, or drag a parameter to preview a value. **Copy for agent** puts the review on your clipboard, and **Copy edit** copies the `parts set` command for the value you tried.

## The four tabs

| Tab | What you do there |
| --- | --- |
| **View** | Turn the model, measure between two faces, cut a section, and see what changed. Overlays color the model by stress, heat, airflow, scan deviation, safety, wear, orbital temperature and more. The menu lists only those that fit the model. |
| **Code** | Read the source with each rule's result beside it. You edit in your own editor. |
| **Try It** | Load the part, move its joints, and read the safety factor along and across the print layers. **Solve** looks for a lighter design that still passes. Circuits show run time, keys show how a click feels, and spacecraft, rotors and magnets show their own physics. **Train preview** learns from the model's variants, so a drag shows an estimate until the exact result is in. |
| **Build It** | Check the plate layer by layer, then export G-code or a drawing. Cards for repair, carbon, CNC, sheet metal, wiring and batch prices appear when the model needs them. |

| Measure · View | Solve · Try It |
| :---: | :---: |
| ![A bearing block with a 54 mm measurement between two holes](docs/assets/01-caliper-view-graphite.png) | ![The Try It tab with the best design found](docs/assets/10-solve-try-rosepine.png) |
| Press `M` and click two faces. | 22.3% lighter, and all five rules still pass. |

| Stock simulation · View | Plate and exports · Build It |
| :---: | :---: |
| ![A servo bracket partly milled out of its billet](docs/assets/09-cam-stock-view-graphite.png) | ![The Build It tab with a print layer and cards for milling and wiring](docs/assets/11-rover-build-gruvbox.png) |
| Drag the slider to watch the mill work. | Printed, milled and wired: a card for each. |

| Failing checks · View | Scan deviation · View |
| :---: | :---: |
| ![A rover joint actuator with seven failing checks](docs/assets/08-rover-view-graphite.png) | ![A bearing block colored by its deviation from a simulated scan](docs/assets/13-metrology-dev-graphite.png) |
| Seven checks fail, so this is not ready to build. | Green is in tolerance. The scan is simulated. |

| Battery fire test · View | Supersonic flow · View |
| :---: | :---: |
| ![An eight-cell battery module colored by heat after one cell fails](docs/assets/19-ev-battery-thermal-rosepine.png) | ![An aerospike nozzle colored by Mach number](docs/assets/20-aerospike-mach-graphite.png) |
| One cell fails. The simulated aerogel holds for 15 minutes. | The air nozzle is assumed, so the readout claims no pass. |

Press `H` to steer the model by hand or view it in AR glasses, through [Holos](https://github.com/ruttydm/holos). It is off by default, and `parts` receives joint positions, never a picture.

![A wireframe hand pinching beside the battery module in the View tab](docs/assets/21-hand-ghost-view-graphite.png)

![A3 shop drawing of the servo bracket](docs/assets/06-servo-drawing-a3.png)

<sub>`parts drawing servo-bracket --paper a3 --projection third`</sub>

`parts` rendered every image on this page. It ships with 11 built-in samples, [10 larger assemblies](samples/frontiers/README.md) and [PartsBench-1000](benchmarks/partsbench-1000/README.md), a benchmark of 1,050 cases.

## Beyond the bench

A part can be strong enough and still burn a finger, corrode at a screw or be impossible to repair. Eleven commands look for that.

![The field synth colored by safety risk, with 9 checks to review and 27 not assessed](docs/assets/23-field-synth-compliance-latte.png)

Teal is low risk and gray was not assessed. Nine small parts could choke a child and 27 surfaces lack heat data, so the readout claims no pass.

| Question | Command | What it checks |
| --- | --- | --- |
| Is it safe to touch? | `parts comply` | Finger access, pinch gaps, small parts and hot surfaces |
| How does a key feel and sound? | `parts feel` | Force, travel, snap and sound |
| Can hands and tools reach? | `parts ergo` | Thumb reach, wrist load, hex-key and soldering access |
| Will it corrode or go brittle? | `parts env` | Metal pairs, chemicals and sunlight |
| Will it survive shipping? | `parts pack` | A carton, a foam cradle and ten simulated drops |
| Can a metal shop make it? | `parts metal-fab` | Casting hot spots, weld warp and trapped LPBF powder |
| Which linkage moves like this? | `parts linkage` | Four-bar linkages and flexures |
| Can it be repaired? | `parts repair` | The shortest teardown to a worn part |
| What does it cost the climate? | `parts lca` | Carbon from material, making and freight |
| Can structure do the work? | `parts meta` | Auxetic pads, quiet ducts and heat lattices |
| Can a broken part come back? | `parts clone` | A scan, rebuilt as an editable `.parts` file |

These are screens, not certificates. Assumptions are labeled, and missing data counts as open. The [lifecycle guide](docs/14-v7-compliance-feel-lifecycle.md) has the methods and limits.

## Deep Continuum & Aerospace Physics (`v8.0`)

Some parts have to survive a launch, an orbit or a strong magnet. Version 8.0 adds eight solvers and four overlays for that.

![A 3U CubeSat colored by orbital temperature, with a warning that it falls below its 0 °C limit](docs/assets/25-cubesat-radiation-graphite.png)

Colors show the warmest each part gets, so this CubeSat looks mild. The readout adds that its coldest part falls to −82 °C. Orbit, paint and limits are assumed, and no heat is conducted between parts.

| Question | Command | What it checks |
| --- | --- | --- |
| Will it bow or whirl? | `parts buckle` | Buckling loads and critical shaft speeds |
| Will a wheel dig in? | `parts dem` | Wheel grip in soil, and grain flow |
| How long will it run? | `parts tribology` | Oil film, pitting, wear and bearing life |
| Will it survive launch? | `parts vibe` | Vibration, shock and sound |
| How hot and cold does it get? | `parts rad` | Sun, shadow and heat radiated to space |
| Does the magnet do its job? | `parts mag` | Field, saturation and heating |
| Is the image sharp? | `parts wave-optics` | Diffraction, coatings and laser heating |
| Where do the ions go? | `parts plasma` | Thrusters, tokamaks and thin gas |

![A tokamak sector with its coils colored by magnetic field, and a readout of 0.035 T](docs/assets/27-tokamak-magneto-rosepine.png)

Only the eight winding packs were solved, at an assumed 1,000 ampere-turns. The rest is not assessed.

The ninth new command, `parts frontiers-verify`, checks that all 10 frontier assemblies (872 parts) are closed solids and runs the solvers that suit each one. Closed does not mean approved: it also flags the cold CubeSat and a saturated motor core. The [v8 guide](docs/15-v8-deep-continuum-physics.md) has the equations, defaults and test results.

## The `.parts` file

A `.parts` file holds the dimensions, the bought hardware, and the rules the part must meet. This is most of [`bearing-block.parts`](samples/bearing-block.parts):

```parts
name     = "608-2RS Bearing Block"
model    = "bearing_block"
printer  = "Bambu Lab P1S"
material = "PETG"

param bore_d = 22.20 mm in 21.80..23.00 step 0.02 "Bearing seat Ø"
param wall   = 5.0 mm   in 1.4..9.0     step 0.5  "Tower wall"

buy bearing = "skf/608-2rs"  x 1 @ 2.40 "SKF 608-2RS Bearing"
buy bolts   = "din912/m4x12" x 2 @ 0.18 "M4×12 Socket Head Cap Screw"

must fit(bearing in housing.seat, gap: 0.04..0.24 mm)
must no_clash(housing, bolts)
must wall >= 1.6 mm
must hold 35 N radial on housing.seat, safety_factor: 2.0
```

Faces have names, such as `housing.seat`, so rules and notes survive an edit. If an agent removes a rule, `git diff` shows it.

A rule that fails gives a code, a measurement and a limit:

| Code | What is wrong |
| --- | --- |
| `#UNIT!` `#REF!` | A unit is missing, or a name does not exist |
| `#SOLID!` `#SKETCH!` | The solid is not closed, or a sketch cannot be solved |
| `#FIT!` `#CAL!` | A fit is out of range, or the printer has no recent calibration |
| `#CLASH!` `#RETAIN!` | Parts overlap, or something cannot be inserted or held |
| `#WALL!` `#OVERHANG!` | A wall is too thin, or a print needs support |
| `#GOUGE!` `#CLAMP!` `#CHATTER!` | The mill would cut the part, hit the vise, or vibrate |
| `#DRAFT!` `#METROLOGY!` | A part would stick in its mold, or a scan is out of tolerance |
| `#BEND!` `#CREEPAGE!` `#AMPACITY!` | A bend is too tight, copper too close, or a wire overloaded |
| `#FOV_CLIP!` `#RF_BLOCKED!` `#VSWR!` `#EMI_LEAK!` | A sensor or antenna is blocked or badly matched, or the housing radiates |
| `#SHATTER!` `#IP_LEAK!` | A drop cracks the part, or water gets past the gasket |
| `#RUNAWAY!` `#SWELL!` | A failing cell sets off the next, or cells outgrow their space |
| `#CHOKED!` `#SHOCK!` | The flow chokes, or a shock wave costs pressure |
| `#FATIGUE_LIFE!` `#DELAM!` `#MOISTURE!` | A part cracks, splits or takes up water over the years |
| `#FINGER_PROBE!` `#PINCH!` `#CHOKE!` `#BURN_RISK!` `#COMPLIANCE!` | Someone could get hurt, or a declaration is missing |
| `#FEEL!` `#WRENCH_SWING!` `#TOOL_ACCESS!` `#ERGO_TORQUE!` | A key feels wrong, a tool cannot reach, or a wrist is strained |
| `#GALVANIC!` `#CHEM!` `#UV_DEGRADE!` | Metals corrode each other, or a plastic breaks down |
| `#PACK_SHOCK!` `#REPAIR_SCORE!` | A drop shocks the product, or it is hard to repair |
| `#HOTSPOT!` `#WELD_WARP!` `#RECOATER!` `#POWDER_TRAP!` `#BINDING!` | Metal shrinks, warps, hits the blade or traps powder, or a linkage jams |
| `#BUCKLE!` `#WHIRL!` | A slender part bows, or a shaft runs near a critical speed |
| `#SINKAGE!` `#ARCHING!` | A wheel sinks or slips, or grains block an outlet |
| `#SCUFF!` `#PITTING!` `#WEAR_LIFE!` | Gears or bearings overheat, pit or wear out |
| `#VIBE_PSD!` `#SRS_EXCEED!` | Vibration or a shock is too strong |
| `#RAD_HOT!` `#RAD_COLD!` | A part gets too hot or cold in orbit |
| `#SATURATION!` `#EDDY_HEAT!` | A core is magnetically full or overheats |
| `#DIFFRACTION!` `#THERMAL_LENS!` | The image blurs, or laser heat shifts the focus |
| `#SPUTTER_LIFE!` `#KNUDSEN_HEAT!` | Ions wear out a grid, or thin gas overheats a wall |
| `#APPROX!` `#STALE!` `#SURROGATE_OOD!` | The result is approximate, stale, or outside what the preview learned |

Those are the 70 diagnostic codes. `parts schema` prints every command and code for an agent.

The checks are calculations, not measurements. Print a `parts calibrate` coupon before you trust a tight fit, and test anything that carries a real load.

## Install & Build

### Arch Linux and Omarchy

```sh
git clone https://github.com/ruttydm/parts && cd parts
./scripts/omarchy.sh
```

This installs to `~/.local/bin` and registers `.parts` files. There is also a [`PKGBUILD`](packaging/PKGBUILD).

### From source

[`rust-toolchain.toml`](rust-toolchain.toml) selects the Rust version.

```sh
cargo build --release --locked --bin parts
./target/release/parts samples/bearing-block.parts
```

On macOS, `./scripts/mac-app.sh` makes an app bundle. On Windows, `.\scripts\windows-msi.ps1` makes an installer.

Before a pull request, run the CI checks: `bash scripts/release-check.sh`.

## CLI & MCP

Teach your agent the format and the commands. The skill is under 2,000 tokens.

```sh
parts skill --install     # Claude Code, Codex, OpenCode, Cursor and .agents/
parts mcp                 # the main commands as 53 MCP tools, for hosts without a shell
```

| To | Run |
| --- | --- |
| Start a new part | `parts init bracket.parts --template bracket` |
| Check it | `parts check bracket.parts --strict` |
| Test strength and motion | `parts try bracket.parts` |
| Find a lighter design | `parts solve bracket.parts --objective mass` |
| Slice for a printer | `parts slice bracket.parts` |
| Plan the milling | `parts cam bracket.parts --post grbl` |
| Make a shop drawing | `parts drawing bracket.parts --paper a3` |
| Export STEP, 3MF, STL, DXF or URDF | `parts build bracket.parts --format step` |
| Turn a STEP file into source | `parts decompile housing.step -o housing.parts` |
| Compare a scan with the model | `parts scan-diff bracket.parts scan.ply` |

The tables above list the v7 and v8 commands. The [v4](docs/12-v4-universal-product-compiler.md) and [frontier](docs/13-v6-frontier-multiphysics.md) guides cover molds, antennas, batteries and supersonic flow. Commands assume defaults for anything undeclared, so read the inputs first.

Most commands take `--json`. They exit with `0` for a pass, `1` for a failed check and `2` for wrong input, so they [work in CI](docs/09-hardware-ci-with-bowerbird.md).

## Architecture

```mermaid
flowchart LR
  file[".parts file"] --> lang["parts-lang"]
  lang --> geom["parts-geom"]
  geom --> proof["parts-proof"]
  geom --> sim["parts-sim"]
  geom --> fab["parts-fab"]
  geom --> view["parts-view"]
  proof --> cli["parts-cli<br/>desktop app · CLI · MCP"]
  sim --> cli
  fab --> cli
  view --> cli
```

| Crate | What it does |
| --- | --- |
| [`parts-lang`](crates/parts-lang) | Reads `.parts` files, checks units, and rebuilds only what changed |
| [`parts-geom`](crates/parts-geom) | Solids, NURBS, sketches, scan repair, and STEP, 3MF, STL and KiCad import |
| [`parts-proof`](crates/parts-proof) | Fits, walls, clearances, scans, safety, corrosion, repair and carbon |
| [`parts-sim`](crates/parts-sim) | Stress, motion, heat, airflow, wear, orbits, magnets, optics, circuits and optimization |
| [`parts-fab`](crates/parts-fab) | Slicing, CAM, molds, sheet metal, packaging and drawings |
| [`parts-view`](crates/parts-view) | The 3D renderer, shared by the app and CLI |
| [`parts-cli`](crates/parts-cli) | The desktop app, built on [Rune](https://github.com/anomalyco/rune), plus the CLI and MCP server |

Every crate forbids `unsafe` code. The [documentation](docs/README.md) goes deeper.

## License

Copyright 2026 Rutger De Maeyer. Licensed under the [Apache License 2.0](LICENSE). See [NOTICE](NOTICE).
