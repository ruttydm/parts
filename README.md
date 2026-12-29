<div align="center">

<img src="packaging/parts.svg" width="84" alt="parts" />

<h1>parts</h1>

<p><strong>A local-first pure-Rust CAD compiler, multi-physics optimizer, 3-axis CNC CAM, KiCad ECAD–MCAD bridge, direct B-rep slicer, and review studio—built for coding agents and Omarchy.</strong></p>

<p>
  <a href="https://github.com/ruttydm/parts/actions/workflows/ci.yml"><img src="https://github.com/ruttydm/parts/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI status" /></a>
  <br />
  <a href="rust-toolchain.toml"><img src="https://img.shields.io/badge/Rust-1.100.1%20%C2%B7%20Edition%202024-e07a5f?style=flat-square&logo=rust&logoColor=f4f1de&labelColor=111317" alt="Rust 1.100.1, Edition 2024" /></a>
  <a href="docs/02-architecture-and-crates.md"><img src="https://img.shields.io/badge/Kernel-Analytic%20B--Rep%20%2B%20NURBS-e07a5f?style=flat-square&labelColor=111317" alt="Kernel: Analytic B-Rep + NURBS" /></a>
  <a href="scripts/release-check.sh"><img src="https://img.shields.io/badge/Safety-%23!%5Bforbid(unsafe__code)%5D-e07a5f?style=flat-square&labelColor=111317" alt="forbid(unsafe_code)" /></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache--2.0-e07a5f?style=flat-square&labelColor=111317" alt="License: Apache-2.0" /></a>
  <a href="https://github.com/ruttydm/parts/stargazers"><img src="https://img.shields.io/github/stars/ruttydm/parts?style=flat-square&color=e07a5f&labelColor=111317" alt="GitHub stars" /></a>
</p>

<p>
  <a href="#features">Features</a> ·
  <a href="#screenshots">Screenshots</a> ·
  <a href="#the-parts-dsl">The .parts DSL</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="#install--build">Install &amp; Build</a> ·
  <a href="#agent-automation">Agent Automation</a> ·
  <a href="#hardware-ci">Hardware CI</a>
</p>

<img src="docs/assets/08-rover-view-graphite.png" width="100%" alt="parts v3.0.0 studio View tab in Graphite theme showing Rover Joint Actuator v3 with 6061-T6 CNC housing, green KiCad 8 PCB, XT30 power and CAN wire harnesses, TPMS gyroid cover, MGN12H rail, and NEMA-17 stepper" />

<sub><code>Rover Joint Actuator v3</code>, rendered live by <code>parts</code> (Graphite theme, shared wgpu + Rune compositor): multi-file assembly combining CNC 6061-T6 housing, native KiCad 8 <code>.kicad_pcb</code>, 3D routed wire harnesses, stress-graded TPMS gyroid cover, and procedural <code>std/*</code> hardware.</sub>

</div>

<br />

`parts` is a calm, native CAD studio for people who design hardware with coding agents. You keep your own editor and agent harness (Claude Code, Codex, OpenCode, Cursor, T3 Code) and open the `.parts` or `.step` file beside it. One pure-Rust binary compiles the geometry, proves calibrated fits and multi-physics constraints, slices exact B-rep curves directly into `G2`/`G3` arc G-code, and generates ISO 128 / ASME Y14.5 shop drawings—with **zero Python, zero C++ CAD kernel FFI, zero WebView, and zero GPL dependencies**.

> [!NOTE]
> **Clean-room Apache-2.0 (`v3.0.0`).** Every one of the 7 workspace crates enforces `#![forbid(unsafe_code)]`, passes **387 automated tests** and CAD/CAM/physics oracles, and links into one self-contained `parts` binary on Linux (`x86_64` and Asahi `aarch64`), macOS, and Windows. See the [crate map](#crate-map) and [full architecture docs](docs/README.md).

## Features

<table>
<tr>
<td width="50%" valign="top">

**Own B-rep kernel, STEP decompiler & 2D sketcher**

`parts-geom` is a clean-room analytic + trimmed-NURBS B-rep kernel with persistent semantic face names (`housing.seat`, `cam.hook`), watertight stress-graded **TPMS implicit lattices** (`Gyroid`, `SchwarzP`, `Diamond`), and a damped Levenberg–Marquardt + Jacobi SVD **2D constraint sketch solver**. Universal **STEP AP214/AP242** import handles external SolidWorks, Fusion, KiCad, and McMaster assemblies—and `parts decompile` turns recognized STEP features straight into editable `.parts` source code.

</td>
<td width="50%" valign="top">

**Bring your own harness (BYO-agent) & modular `std/*`**

No chat sidebar, no API keys, no model picker, and no 200-button CAD ribbon. Compose multi-file assemblies with `use "./sub.parts"`, offline `.pack.toml` hardware packs, and 13 procedural `std/*` B-rep components (`std/nema17`, `std/mgn12h`, `std/2020-extrusion`, `std/din912`, `std/xt30`, `std/usb-c`, etc.). Teach any coding agent in one command: `parts skill --install` (`1,845` tokens) or `parts mcp` (**16 tools**).

</td>
</tr>
<tr>
<td width="50%" valign="top">

**Autonomous `parts solve` & multi-physics proof**

Drawn and printed dimensions are separate currencies calibrated via `parts calibrate`. Sixteen hard physical diagnostics (`#UNIT!`, `#REF!`, `#SOLID!`, `#FIT!`, `#CAL!`, `#CLASH!`, `#WALL!`, `#OVERHANG!`, `#RETAIN!`, `#WARP!`, `#BEND!`, `#CREEPAGE!`, `#SKETCH!`, `#GOUGE!`, `#CLAMP!`, `#CHATTER!`) guard every edit—while `parts solve` runs adjoint-guided augmented-Lagrangian + Pareto optimization to auto-tune parameters until every rule passes at minimum mass.

</td>
<td width="50%" valign="top">

**Native KiCad ECAD–MCAD & 3D wire harness routing**

`board "controller.kicad_pcb"` parses KiCad 6/7/8/9 S-expressions directly in pure Rust—extracting `Edge.Cuts`, mounting holes, 3D courtyards, connector plug-clearance envelopes, IC thermal loads (wired straight into CHT airflow cooling), and `#CREEPAGE!` spacing. `route wire` runs 3D obstacle-avoiding A* + Bishop-frame spline harness routing with exact Menger curvature `#BEND!` proof and wire cut-list BOMs.

</td>
</tr>
<tr>
<td width="50%" valign="top">

**3-axis/3+2 CNC CAM, dexel stock sim & B-rep slicer**

`parts cam` plans Facing, Adaptive/Trochoidal Pockets, Contour Finishing, Helical Bores (with automatic H7 spring passes), `G83` Peck Drilling, and Chamfering—simulating live 3D dexel stock removal, Altintas–Budak chatter lobes, endmill/wall deflection, and `#GOUGE!`/`#CLAMP!` checks for **GRBL, LinuxCNC, Haas NGC, and Fanuc**. Alongside it, `parts-fab` slices B-rep arcs straight to `G2`/`G3` 3D-print G-code, unfolds sheet metal (`DXF R12` + `1:1 PDF`), and exports `URDF`.

</td>
<td width="50%" valign="top">

**ISO 128 / ASME Y14.5 shop drawings & Omarchy UI**

`parts drawing` emits print-ready offline `%PDF-1.4` A3/A4 engineering blueprints with real `MeshBvh` hidden-line removal, chain-dash bore centerlines, zero-crossing bore callouts, ISO 286 tolerances, GD&T Datums & Feature Control Frames, shaded isometric views, BOM tables, and vector Third/First-Angle projection cones. The desktop studio runs on native Rust + [Rune](https://github.com/anomalyco/rune) with live Omarchy palette, font, and Hyprland corner-radius syncing.

</td>
</tr>
</table>

## Screenshots

Every capture below is rendered directly by `parts` (shared `wgpu` renderer and pure-Rust PDF generator)—not external mockups.

| 3D CNC CAM Dexel Stock Sim · View (`Graphite`) | Autonomous `parts solve` Pareto · Try It (`Rosé Pine`) |
| :---: | :---: |
| ![3D CNC dexel stock removal and trochoidal toolpaths on servo-bracket](docs/assets/09-cam-stock-view-graphite.png) | ![Autonomous Solve Pareto frontier card in Try It tab](docs/assets/10-solve-try-rosepine.png) |
| Live 3D billet material removal (`85%` simulated) showing machined 6061-T6 cavity, amber rest stock, `0 gouges`, and glowing CNC toolpaths. | Closed-loop physics optimizer converging to `−22.3%` mass with `5/5` passing rules, labeled Pareto frontier, wrapped parameter chips, and 1-click `Keep best`. |

| CNC CAM + Wire Harness + Slicer · Build It (`Gruvbox`) | 3D Digital Caliper · View (`Graphite`) |
| :---: | :---: |
| ![Build It tab on Rover Joint Actuator v3 with CNC CAM chatter check, wire harness cut-list, and G2/G3 build plate](docs/assets/11-rover-build-gruvbox.png) | ![3D digital caliper measuring 54.000 mm bolt pitch on bearing-block](docs/assets/01-caliper-view-graphite.png) |
| Side-by-side additive & subtractive fabrication: `162 G2/G3 arcs`, `GRBL/LinuxCNC/Haas/Fanuc` CNC CAM with `#CHATTER!` stability margin, and `16/22 AWG` wire cut-list. | Press `M` (or run `parts measure`) to measure exact Cylinder–Cylinder pitch, coaxiality, Plane–Plane gaps, and web walls with one-click agent `Copy`. |

| Live SIMP TopoDensity · Try It (`Rosé Pine`) | Articulated Mechanism & H8 FEA · Try It (`Gruvbox`) |
| :---: | :---: |
| ![Overhang-aware SIMP topology optimization heatmap in Try It tab](docs/assets/02-topo-try-rosepine.png) | ![Geared compliant latch at 45 degrees with live joint playback, XPBD motion check, and orthotropic H8 FEA](docs/assets/04-geared-latch-try-gruvbox.png) |
| Live overhang-aware topology optimization (`−52.3%` compliance, `0%` overhang violations) with `Apply to Build It` graded infill coupling. | Smooth `60 fps` cached joint playback (`Play`/`Pause`), 120 Hz XPBD kinematics, orthotropic XY/Z safety gauges, modal resonance (`f1`), and adjoint levers. |

| Pure-Rust A3 Third-Angle CNC Drawing PDF | True 1:1 A4 First-Angle Blueprint PDF |
| :---: | :---: |
| ![A3 Third-Angle ISO/ASME shop drawing PDF of Precision CNC Servo Bracket](docs/assets/06-servo-drawing-a3.png) | ![A4 First-Angle 1:1 shop drawing PDF of 608-2RS Bearing Block](docs/assets/07-bearing-drawing-a4.png) |
| `parts drawing samples/servo-bracket.parts --paper a3 --projection third`: BVH hidden-line removal, `Ø20.00 H7/g6` GD&T FCF, Datums `A`/`B`, shaded iso, and BOM. | `parts drawing samples/bearing-block.parts --paper a4 --projection first`: true `1:1` scale, calibrated bore tolerances, blue chain-dash centerlines, and First-Angle cone. |

## The `.parts` DSL

Declarative, unit-checked, deterministic, and compact enough that the entire agent grammar fits in **~1,819 tokens** (`parts skill --install`). Requirements live as `must` assertions right beside the geometry so an agent can never silently drop a fit, thermal, or strength spec without it showing up in `git diff`.

```parts
part "608-2RS Bearing Block"
material PETG
printer "Bambu P1S" (layer: 0.20 mm, nozzle: 0.40 mm)

param seat_d = 22.20 mm in 21.80..22.80 step 0.05  # calibrated bore Ø
param pitch  = 54.0 mm  in 46.0..66.0   step 1.0   # M4 mount pitch
param wall   = 5.0 mm   in 2.5..9.0     step 0.5   # tower wall thickness

buy bearing = "skf/608-2rs"
buy bolts   = 2x "din912/m4x12"

# Declarative physical proofs (verified by `parts check` and CI)
must fit bearing in housing.seat, gap: 0.04..0.24 mm
must hold 35 N on housing.seat, safety_factor: 2.0
must keep wall >= 1.6 mm
must keep overhang <= 48 deg
```

### Hard Physical Diagnostics

| Code | What it catches |
| --- | --- |
| `#UNIT!` | Incompatible physical units or bare unitless dimensions |
| `#REF!` | Missing or ambiguous named-face path (lists valid candidate paths) |
| `#SOLID!` | Open boundary edges, non-manifold topology, or zero-volume solids |
| `#FIT!` | Worst-case calibrated print/ISO 286 clearance outside the declared fit interval |
| `#CAL!` | Missing or stale printer dimensional / spool strength calibration coupon |
| `#CLASH!` | Unintended BVH solid interference between parts or bought hardware |
| `#WALL!` | Wall thickness below process minimum (FDM nozzle / CNC tool / sheet gauge) |
| `#OVERHANG!` | Unsupported overhang angle or floating first-layer islands |
| `#RETAIN!` | Missing fastener engagement, retention, or 3+2 CNC tool access |
| `#WARP!` | Corner cooling curl or bed-adhesion peel stress exceeding limits |
| `#BEND!` | Routed 3D wire harness bend radius below AWG insulation limit |
| `#CREEPAGE!` | High-voltage KiCad PCB pad spacing below declared creepage limit |
| `#SKETCH!` | Under-constrained, over-constrained, or unsolvable 2D constraint sketch |
| `#GOUGE!` / `#CLAMP!` / `#CHATTER!` | CNC toolpath stock gouge, vise jaw collision, or Altintas chatter instability |
| `#APPROX!` | Approximate mesh input (`STL`/`3MF`) where `--require-exact` demands B-rep/STEP |

## Architecture

One workspace, one B-rep truth, one shared `wgpu` GPU device (`Gpu::try_from_wgpu` / `App::with_gpu`), zero runtime glue.

```mermaid
flowchart LR
  subgraph agents["Any Coding Agent / Terminal"]
    cli["parts CLI · JSON"]
    mcp["parts mcp · 16 tools"]
    skill["parts skill --install"]
  end
  subgraph core["parts · Pure-Rust Workspace (#![forbid(unsafe_code)])"]
    lang["parts-lang<br/>.parts DSL · DAG · Partdown 2"]
    geom["parts-geom<br/>Analytic B-Rep · NURBS · STEP · BVH"]
    proof["parts-proof<br/>#FIT! · ISO 286 · CNC DFM · Monte Carlo"]
    sim["parts-sim<br/>H8 FEA · XPBD · LBM CFD · CHT · Adjoint"]
    fab["parts-fab<br/>B-Rep G2/G3 Slicer · Shop PDF · DXF · URDF"]
    view["parts-view<br/>Shared wgpu Renderer · WGSL Compute · Caliper"]
    studio["parts-cli<br/>Rune Desktop Studio · Omarchy Live Theme"]
  end
  cli --> lang
  mcp --> lang
  skill -. teaches .-> cli
  lang --> geom
  geom --> proof
  geom --> sim
  geom --> fab
  geom --> view
  fab <--> sim
  proof --> studio
  sim --> studio
  fab --> studio
  view --> studio
```

### Crate map

Seven crates, Rust `1.100.1`, Edition `2024`, zero `unsafe`, zero GPL/LGPL/AGPL dependencies (verified in CI by [scripts/release-check.sh](scripts/release-check.sh)).

| Crate | Responsibility |
| --- | --- |
| [`parts-geom`](crates/parts-geom) | Clean-room analytic B-rep, trimmed NURBS, rolling-ball fillets, universal STEP AP214/AP242 import & feature recognition, 3MF/STL I/O, and `MeshBvh` spatial queries |
| [`parts-lang`](crates/parts-lang) | Unit-safe `.parts` and Partdown 2 parser, incremental content-hashed DAG, declarative evaluator, joint articulation, and metric hardware catalog |
| [`parts-proof`](crates/parts-proof) | Calibrated FDM bore metrology, spool strength calibration, ISO 286-1/2 tolerance tables, 3+2/5-axis CNC DFM, overhang/island checks, and Monte Carlo stackups |
| [`parts-sim`](crates/parts-sim) | Matrix-free orthotropic H8 FEA, toolpath-exact seam FEA, thermal warpage, TPU hyperelasticity, J2 plasticity, buckling, bolted contact, XPBD, CHT, magnetics, Lanczos modal, drop impact, SIMP topology opt, and adjoint gradients |
| [`parts-fab`](crates/parts-fab) | Direct B-rep `G2`/`G3` G-code slicer, organic tree supports, scarf seams, inverse pre-warp, mouse ears, Klipper/Bambu dispatch, K-factor sheet-metal unfold (`DXF` + `1:1 PDF`), `URDF`, and pure-Rust ISO/ASME 2D shop drawing PDFs |
| [`parts-view`](crates/parts-view) | Shared `wgpu` PBR + wireframe/section/diff/FEA/Thermal/Flow/Modal/TopoDensity renderer, WGSL LBM/thermal compute shaders, 3D digital caliper, and headless PNG output |
| [`parts-cli`](crates/parts-cli) | Native Rune desktop studio with live Omarchy theming, full CLI (`check`, `render`, `snap`, `inspect`, `measure`, `diff`, `try`, `optimize`, `build`, `drawing`, `calibrate`, `notes`, `skill`), and 12-tool stdio MCP server |

## Install & Build

### Arch Linux & Omarchy

```sh
git clone https://github.com/ruttydm/parts && cd parts
./scripts/omarchy.sh
```

Installs `~/.local/bin/parts`, the `.parts` MIME type, vector icon, and desktop entry. An AUR-ready [`packaging/PKGBUILD`](packaging/PKGBUILD) is included.

### macOS & Windows

```sh
# macOS (.app bundle)
./scripts/mac-app.sh
```

```powershell
# Windows (.msi installer via WiX)
.\scripts\windows-msi.ps1
```

### Build & verify from source

Install Rust (`rust-toolchain.toml` pins `1.100.1` with `rustfmt` and `clippy`):

```sh
git clone https://github.com/ruttydm/parts && cd parts
cargo build --release --locked --bin parts

# Open a flagship sample in the desktop studio
./target/release/parts samples/servo-bracket.parts

# Run the full clean-room hygiene, clippy, test & packaging gate (387 tests)
bash scripts/release-check.sh --skip-fmt
```

## Agent Automation

Every button in the desktop studio maps 1:1 to a scriptable CLI command with `--json` output and deterministic exit codes (`0` pass, `1` physical failure, `2` usage/parse error).

```sh
# 1. Teach Claude Code, Codex, OpenCode, Cursor, and .agents/ in one command (~1,845 tokens)
parts skill --install

# 2. Verify all physical rules & calibrated tolerances (CI exit code 1 on failure)
parts check samples/bearing-block.parts --json --strict

# 3. Inspect faces, STEP features, KiCad PCBs, wire harnesses, or measure exact distances
parts inspect external-housing.step --features --json
parts decompile external-housing.step -o editable.parts --json
parts board samples/rover-actuator/foc-controller.kicad_pcb --min-creepage 2.5 --json
parts harness samples/rover-actuator/rover-actuator.parts --cut-list wires.csv --json
parts measure samples/bearing-block.parts housing.mounts[left] housing.mounts[right] --json

# 4. Run multi-physics, autonomous Pareto solving, or overhang-aware topology opt
parts solve samples/bearing-block.parts --objective mass --json
parts try samples/actuator-pod.parts --thermal --cfd --modal --drop 1.5 --gradients --json
parts optimize samples/bearing-block.parts --volfrac 0.45 --overhang 45 --json

# 5. Plan 3-axis/3+2 CNC CAM G-code, render 3D stock removal, or emit ISO shop drawings
parts cam samples/servo-bracket.parts --post haas --out servo.nc --json
parts render samples/servo-bracket.parts --cam-sim 0.85 -o stock.png
parts drawing samples/servo-bracket.parts --paper a3 --projection third -o servo-bracket.pdf

# 6. Slice 3D-print G-code, unfold sheet metal, export STEP AP242 / 3MF / URDF, or calibrate
parts build samples/servo-bracket.parts --format gcode --scarf --pre-warp -o dist/
parts calibrate coupon --printer "Bambu P1S" --material PETG -o coupon.step

# 7. Expose all 16 tools over MCP stdio for chat-only hosts
parts mcp
```

## Hardware CI

`parts` ships first-class GitHub Actions ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) and [Bowerbird](docs/09-hardware-ci-with-bowerbird.md) Ruby v2.1 hardware pipelines ([`.bowerbird/`](.bowerbird/README.md)) so mechanical pull requests run the same automated proof checks as software—blocking merges on `#FIT!`, `#CLASH!`, `#WALL!`, `#THERMAL!`, or `#WARP!` regressions and publishing 3D spatial diff renders, BOM diffs, and print-ready shop drawings on every commit.

## Documentation

Deep architecture and physics specs live under [`docs/`](docs/README.md):

1. [Vision, Philosophy & Clean-Room Boundaries](docs/01-vision-and-principles.md)
2. [Master Architecture & 7-Crate Workspace](docs/02-architecture-and-crates.md)
3. [Geometry Kernel (`parts-geom`) & DSL (`parts-lang`)](docs/03-geometry-kernel-and-dsl.md)
4. [Physical Proof Engine (`parts-proof`) & Simulation (`parts-sim`)](docs/04-physical-proof-and-try-it.md)
5. [Direct B-Rep Slicer & Fabrication (`parts-fab`)](docs/05-brep-slicer-and-build-it.md)
6. [Desktop UI, Omarchy Theming & CLI/MCP Contract](docs/06-ui-ux-and-cli-contract.md)
7. [Object-Driven Roadmap & CI Oracle Strategy](docs/07-roadmap-and-oracles.md)
8. [Real-World Vertical Integration Scenarios](docs/08-vertical-integration-scenarios.md)
9. [Hardware CI/CD With Bowerbird & Self-CI Oracles](docs/09-hardware-ci-with-bowerbird.md)
10. [Multi-Physics Roadmap & Differentiable Design](docs/10-physics-roadmap-and-multiphysics.md)
11. [v3.0 Full-Stack Hardware Factory Architecture](docs/11-v3-hardware-factory.md)

## License

Copyright 2026 **Rutger De Maeyer**.

Licensed under the **Apache License, Version 2.0** — see [LICENSE](LICENSE) and [NOTICE](NOTICE) for details.
