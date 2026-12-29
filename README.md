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
  <a href="#the-parts-file">The .parts file</a> ·
  <a href="#install--build">Install &amp; Build</a> ·
  <a href="#cli--mcp">CLI &amp; MCP</a> ·
  <a href="#architecture">Architecture</a>
</p>

<img src="docs/assets/08-rover-view-graphite.png" width="100%" alt="The View tab with a rover joint actuator: its parts, checks and pins on the left, the 3D model in the middle, and the parameter tray below" />

<sub>A rover actuator under review. Seven checks still fail, so it is not ready to build.</sub>

</div>

<br />

Coding agents are good at text and bad at knowing whether a bearing will fit. `parts` gives them a text format for mechanical parts, and gives you a place to check the result.

Your agent writes and edits `.parts` files with the tools it already has. You open the same file in `parts`, look at the model, read the checks and leave notes. When the part is right, you export it for a printer, a mill or a machine shop. There is no chat panel, no account and no API key.

It is one Rust binary for Linux, macOS and Windows. The geometry kernel, checks, simulation, slicer and CAM are all in this repository.

## How it works

**1. Review.** The agent asks what needs attention. It gets your pins, the failing checks with their line numbers, and the parameters it may change.

```sh
parts review bearing-block.parts
```

**2. Set.** It changes one value. `parts` rewrites that number, leaves the rest of the file alone, and runs the checks again.

```sh
parts set bearing-block.parts wall=6mm --check
```

```text
Updated bearing-block.parts:
  wall (L14): 5 -> 6 mm
  Check: PASS (0 fail) -> PASS (0 fail) · Mass: 52.9 g -> 55.1 g (+2.2 g)
```

**3. Look.** It renders what moved, and so can you. The desktop app follows the file, so the new shape is already on your screen.

```sh
parts render bearing-block.parts --changes -o changes.png
```

It works the other way too. Click a face to pin a note to it, or drag a parameter to preview a value. **Copy for agent** puts the whole review on your clipboard, and **Copy edit** copies the `parts set` command for the value you tried.

## The four tabs

| Tab | What you do there |
| --- | --- |
| **View** | Turn the model, measure between two faces, cut a section, and see what changed. Overlays show overhangs, stress, heat, airflow, vibration, leftover stock, scan deviation, mold filling, antenna clearance, battery heat or supersonic flow. The menu lists only those that fit the model. |
| **Code** | Read the source with each rule's result beside it. It is read-only: your agent edits the file, or you open it in your own editor. |
| **Try It** | Put a load on the part, move its joints, and read the safety factor along and across the print layers. **Solve** looks for a lighter design that still passes. Circuits show voltage, wire loss and run time. **Train preview** learns a model from its own variants, so dragging a parameter shows an estimate until the exact result is in. |
| **Build It** | Check the plate layer by layer, then export G-code or a drawing. CNC, sheet-metal, wiring and batch prices appear only for models that need them. |

| Measure · View | Solve · Try It |
| :---: | :---: |
| ![A bearing block with a 54 mm measurement between its two mounting holes](docs/assets/01-caliper-view-graphite.png) | ![The Try It tab with the best design found: 22.3% lighter, with every rule passing](docs/assets/10-solve-try-rosepine.png) |
| Press `M` and click two faces. | 22.3% lighter, and all five rules still pass. |

| Stock simulation · View | Plate and exports · Build It |
| :---: | :---: |
| ![A servo bracket partly milled out of its billet, with toolpaths above it](docs/assets/09-cam-stock-view-graphite.png) | ![The Build It tab with one print layer on the plate, the export buttons, and cards for milling and wiring](docs/assets/11-rover-build-gruvbox.png) |
| Drag the slider to watch the mill work through the billet. | This model is printed, milled and wired, so it has a card for each. |

| Printed, milled and wired · View | Scan deviation · View |
| :---: | :---: |
| ![A drone sensor pod with a circuit board, two wires and a gimbal](docs/assets/12-quad-drone-view-graphite.png) | ![A bearing block colored by its deviation from a simulated scan](docs/assets/13-metrology-dev-graphite.png) |
| The [quad drone pod](samples/quad-drone-pod/quad-drone-pod.parts) sample. | Green is in tolerance. This scan is simulated. |

| Battery fire test · View | Supersonic flow · View |
| :---: | :---: |
| ![An eight-cell battery module colored by heat after one cell fails, with a readout saying it was contained for 15 minutes](docs/assets/19-ev-battery-thermal-rosepine.png) | ![An aerospike nozzle colored from subsonic at the base to supersonic at the tip](docs/assets/20-aerospike-mach-graphite.png) |
| One cell is forced to fail. In this simulation the aerogel holds the rest for 15 minutes. | An assumed air nozzle laid over the model, so the readout says so and claims no pass. |

The [EV battery module](samples/ev-battery-module/ev-battery-module.parts) has 100 parts: eight cells, aerogel walls, a cold plate, a gasket lid and a circuit board. The [frontier guide](docs/13-v6-frontier-multiphysics.md) explains each of these simulations, what it assumes and how it was checked.

Press `H` to steer the model with your hands and look around it with AR glasses, through [Holos](https://github.com/ruttydm/holos).
Pinch to orbit, use both hands to zoom, sweep a palm to cut a section, or point at a face and hold still to pick it.
It is off until you switch it on. Holos owns the camera, and `parts` receives joint positions, never a picture.

![The View tab with hand control on: a wireframe hand pinching beside the battery module, above the view presets](docs/assets/21-hand-ghost-view-graphite.png)

| A3 drawing, third angle | A4 drawing, first angle |
| :---: | :---: |
| ![A3 shop drawing of the servo bracket with tolerances, datums and a bill of materials](docs/assets/06-servo-drawing-a3.png) | ![A4 shop drawing of the bearing block at true size](docs/assets/07-bearing-drawing-a4.png) |
| `parts drawing servo-bracket --paper a3 --projection third` | `parts drawing bearing-block --paper a4 --projection first` |

| Aerospike thruster · Frontiers | Compact tokamak sector · Frontiers |
| :---: | :---: |
| ![A 119-part regeneratively cooled aerospike rocket thruster rendered by parts](docs/assets/16-aerospike-thruster.png) | ![A 169-part compact toroidal fusion tokamak sector with copper coils and quartz viewports](docs/assets/17-tokamak-sector.png) |
| 119 watertight parts from [the Frontiers gallery](samples/frontiers/README.md). | 169 parts: vacuum torus, D-shaped coils and viewports. |

`parts` rendered every image on this page. On Omarchy the app follows your desktop theme. The repository also ships [10 frontier assemblies](samples/frontiers/README.md) (872 watertight parts) and [PartsBench-1000](benchmarks/partsbench-1000/README.md) (1,050 parametric, edit-survival and adversarial cases).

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

Faces have names, such as `housing.seat`, so a rule or a note still points at the right place after an edit. The rules live next to the dimensions, so an agent that removes one shows up in `git diff`.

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
| `#BEND!` `#CREEPAGE!` `#AMPACITY!` | A bend is too tight, high-voltage copper is too close, or a wire carries too much |
| `#FOV_CLIP!` `#RF_BLOCKED!` `#VSWR!` `#EMI_LEAK!` | A sensor or antenna is blocked, badly matched, or the housing radiates |
| `#SHATTER!` `#IP_LEAK!` | A drop cracks the part, or water gets past the gasket |
| `#RUNAWAY!` `#SWELL!` | A failing cell sets off the next one, or the cells outgrow their space |
| `#CHOKED!` `#SHOCK!` | The flow reaches its limit in the throat, or a shock wave costs pressure |
| `#FATIGUE_LIFE!` `#DELAM!` `#MOISTURE!` | Over the years a part cracks, its layers separate, or it takes up water |
| `#APPROX!` `#STALE!` `#SURROGATE_OOD!` | The result is approximate, out of date, or outside what the preview learned |

Those are the 34 proof codes. `parts schema` prints every command and code for an agent.

The checks are calculations, not measurements. Print a calibration coupon with `parts calibrate` before you trust a tight fit, and test anything that carries a real load.

## Install & Build

### Arch Linux and Omarchy

```sh
git clone https://github.com/ruttydm/parts && cd parts
./scripts/omarchy.sh
```

This builds `parts`, installs it to `~/.local/bin`, and registers `.parts` files with your desktop. There is also a [`PKGBUILD`](packaging/PKGBUILD).

### From source

You need Rust. [`rust-toolchain.toml`](rust-toolchain.toml) selects the version.

```sh
cargo build --release --locked --bin parts
./target/release/parts samples/bearing-block.parts
```

On macOS, `./scripts/mac-app.sh` makes an app bundle. On Windows, `.\scripts\windows-msi.ps1` makes an installer.

Before you open a pull request, run the same checks as CI:

```sh
bash scripts/release-check.sh
```

## CLI & MCP

Teach your agent the format and the commands. The skill is under 2,000 tokens.

```sh
parts skill --install     # Claude Code, Codex, OpenCode, Cursor and .agents/
parts hand status --json  # inspect Holos and verify local MediaPipe models
parts hand setup          # print download and checksum commands for missing models
parts xr status --json    # inspect glasses and pose (parts xr recenter resets the origin)
parts mcp                 # the main commands as 34 MCP tools, for hosts without a shell
```

`parts hand` and `parts xr` talk to the [Holos](https://github.com/ruttydm/holos) daemon over
`$PARTS_HOLOS_SOCK` or `$XDG_RUNTIME_DIR/holos.sock`. Without a daemon, a relay can send frames to
UDP `127.0.0.1:52999` (`PARTS_HAND_UDP`). The two MCP tools for them only read.

| To | Run |
| --- | --- |
| Start a new part | `parts init bracket.parts --template bracket` |
| Check it | `parts check bracket.parts --strict` |
| Measure between two faces | `parts measure bracket.parts <face> <face>` |
| Test strength and motion | `parts try bracket.parts` |
| Find a lighter design | `parts solve bracket.parts --objective mass` |
| Slice for a printer | `parts slice bracket.parts` |
| Plan the milling | `parts cam bracket.parts --post grbl` |
| Make a shop drawing | `parts drawing bracket.parts --paper a3` |
| Export STEP, 3MF, STL, DXF or URDF | `parts build bracket.parts --format step` |
| Turn a STEP file into source | `parts decompile housing.step -o housing.parts` |
| Design an injection mold | `parts mold clip.parts` |
| Plan 5-axis milling or turning | `parts cam5x yoke.parts`, `parts lathe shaft.parts` |
| Compare a scan with the model | `parts scan-diff bracket.parts scan.ply` |
| Test sizes and temperatures | `parts test pod.parttest` |
| Check battery and wiring | `parts circuit pod.parts` |
| Simulate a driven joint | `parts sim pod.parts` |
| Estimate rotor loads and noise | `parts aero pod.parts` |
| Check a sensor or antenna | `parts optics pod.parts`, `parts rf pod.parts` |
| Look for radio leaks | `parts em pod.parts --freq-ghz 2.45` |
| Drop it | `parts mpm pod.parts --drop-m 1.8` |
| Check a gasket and a cold plate | `parts multiphase module.parts --ip67 --depth-m 1` |
| Make one battery cell fail | `parts battery module.parts --barrier-mm 3` |
| Solve stress on the exact surfaces | `parts iga bracket.parts --load-n 120` |
| Run supersonic flow | `parts compressible nozzle.parts --area-ratio 2` |
| Age it ten years | `parts durability bracket.parts --years 10 --rh-pct 85` |
| Train the fast preview | `parts train-surrogate bracket.parts` |
| Price a batch | `parts factory pod.parts --qty 1,100` |
| Make a 3D page for a pull request | `parts pr-pack pod.parts` |

The [v4 guide](docs/12-v4-universal-product-compiler.md) and the [frontier guide](docs/13-v6-frontier-multiphysics.md) cover the newer commands and their limits. A frontier command fills in defaults for what your file does not declare, so read its inputs before you trust its answer.

Most commands take `--json`. They exit with `0` when everything passes, `1` when a check fails and `2` when the input is wrong, so they work in CI as they are. [Hardware CI](docs/09-hardware-ci-with-bowerbird.md) has an example.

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
| [`parts-geom`](crates/parts-geom) | Solids, NURBS surfaces, sketches, and STEP, 3MF, STL and KiCad import |
| [`parts-proof`](crates/parts-proof) | Fits, walls, overhangs, clearances, tolerances, tool access and scans |
| [`parts-sim`](crates/parts-sim) | Stress, motion, heat, airflow, vibration, circuits, batteries, radio fields and optimization |
| [`parts-fab`](crates/parts-fab) | Slicing, CAM, molds, sheet-metal unfolding, drawings and URDF |
| [`parts-view`](crates/parts-view) | The 3D renderer, shared by the app and the command line |
| [`parts-cli`](crates/parts-cli) | The desktop app, built on [Rune](https://github.com/anomalyco/rune), plus the CLI and MCP server |

Every crate forbids `unsafe` code. The [documentation](docs/README.md) covers each part in depth.

## License

Copyright 2026 Rutger De Maeyer. Licensed under the [Apache License 2.0](LICENSE). See [NOTICE](NOTICE).
