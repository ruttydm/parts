<div align="center">

<img src="packaging/parts.svg" width="84" alt="parts" />

<h1>parts</h1>

<p><strong>A local-first Rust CAD compiler, multi-physics verifier, direct B-rep slicer, and review studio—built for coding agents and Omarchy.</strong></p>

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

<img src="docs/assets/01-caliper-view-graphite.png" width="100%" alt="parts studio View tab in Graphite theme showing a 608-2RS bearing block with live 3D digital caliper measurement, review pins, physical checks, and parameter sliders" />

<sub>The review studio, rendered live by <code>parts</code> (Graphite theme, shared wgpu + Rune compositor). Your agent edits <code>.parts</code> files; <code>parts</code> proves every fit, load, thermal limit, and toolpath.</sub>

</div>

<br />

`parts` is a calm, native CAD studio for people who design hardware with coding agents. You keep your own editor and agent harness (Claude Code, Codex, OpenCode, Cursor, T3 Code) and open the `.parts` or `.step` file beside it. One pure-Rust binary compiles the geometry, proves calibrated fits and multi-physics constraints, slices exact B-rep curves directly into `G2`/`G3` arc G-code, and generates ISO 128 / ASME Y14.5 shop drawings—with **zero Python, zero C++ CAD kernel FFI, zero WebView, and zero GPL dependencies**.

> [!NOTE]
> **Clean-room Apache-2.0 (`v2.2.0`).** Every one of the 7 workspace crates enforces `#![forbid(unsafe_code)]`, passes 340 automated tests and physics/CAD oracles, and links into one self-contained `parts` binary on Linux (`x86_64` and Asahi `aarch64`), macOS, and Windows. See the [crate map](#crate-map) and [full architecture docs](docs/README.md).

## Features

<table>
<tr>
<td width="50%" valign="top">

**Own B-rep kernel, zero lossy boundaries**

`parts-geom` is a clean-room analytic + trimmed-NURBS B-rep kernel with persistent semantic face names (`housing.seat`, `cam.hook`, `cnc_base.bearing_bore`). Universal **STEP AP214/AP242** import handles external SolidWorks, Fusion, KiCad, and McMaster assemblies—automatically scaling units, tessellating `FACE_BOUND` holes and rational NURBS, and recognizing bores, counterbores, bosses, and pockets.

</td>
<td width="50%" valign="top">

**Bring your own harness (BYO-agent)**

No chat sidebar, no API keys, no model picker, and no 200-button CAD ribbon. Files stay in place on disk and live-reload on every edit—keeping the last good solid on screen if an agent breaks syntax mid-turn. Drop review pins onto named faces, inspect 3D spatial diffs, measure exact distances with the 3D caliper (`M`), drag sliders to preview (`Keep` writes one number), and teach any agent in one command: `parts skill --install` or `parts mcp`.

</td>
</tr>
<tr>
<td width="50%" valign="top">

**Unknown never becomes pass**

Drawn dimensions and printed dimensions are treated as different currencies; a physical calibration coupon (`parts calibrate` + `parts calibrate strength`) is the dated exchange rate in `parts.lock`. Ten+ hard physical diagnostics (`#UNIT!`, `#REF!`, `#SOLID!`, `#FIT!`, `#CAL!`, `#CLASH!`, `#WALL!`, `#OVERHANG!`, `#RETAIN!`, `#WARP!`, `#APPROX!`) catch binding bearings, thin walls, unsupported islands, and uncalibrated holes before you burn filament or aluminum.

</td>
<td width="50%" valign="top">

**Multi-physics & differentiable inverse design**

`parts-sim` runs locally on your GPU/CPU with zero cloud credits: toolpath-exact anisotropic H8 FEA (XY vs. Z-interlayer delamination), nonlinear TPU hyperelasticity, J2 plasticity, snap-fit buckling, VDI 2230 bolted-flange contact, print warpage + inverse pre-warp, `wgpu` compute D3Q19 LBM airflow CFD, conjugate heat transfer (CHT), 3D magnetostatics, Lanczos modal vibration (`f1..f10`), 14-orientation drop impact, 1,000-sample Monte Carlo tolerance stackups, overhang-aware SIMP topology optimization, and **adjoint physics gradients (`--gradients --json`)**.

</td>
</tr>
<tr>
<td width="50%" valign="top">

**Direct B-rep slicer, CNC DFM & sheet metal**

`parts-fab` slices exact analytic cylinders directly into smooth `G2`/`G3` arcs, applies per-bore calibration offsets without distorting cosmetic walls, preserves named-face seams and scarf joints across edits, and supports organic tree supports, mouse-ear warpage pads, FEA stress-zone reinforcement, multi-material purge towers, and direct Klipper Moonraker / Bambu MQTT dispatch—plus 3+2 CNC DFM, ISO 286 fits, K-factor sheet-metal unfold (`DXF R12` + `1:1 PDF`), and robotics `URDF` export.

</td>
<td width="50%" valign="top">

**ISO 128 / ASME Y14.5 shop drawings & Omarchy UI**

`parts drawing` emits print-ready offline `%PDF-1.4` A3/A4 engineering blueprints with real `MeshBvh` hidden-line removal, chain-dash bore centerlines, zero-crossing bore callouts, ISO 286 tolerances, GD&T Datums & Feature Control Frames, shaded isometric views, BOM tables, and vector Third/First-Angle projection cones. The desktop studio runs on native Rust + [Rune](https://github.com/anomalyco/rune) with live Omarchy palette, font, and Hyprland corner-radius syncing.

</td>
</tr>
</table>

## Screenshots

Every capture below is rendered directly by `parts` (shared `wgpu` renderer and pure-Rust PDF generator)—not external mockups.

| 3D Digital Caliper · View (`Graphite`) | Live SIMP TopoDensity · Try It (`Rosé Pine`) |
| :---: | :---: |
| ![3D digital caliper measuring 54.000 mm bolt pitch on bearing-block](docs/assets/01-caliper-view-graphite.png) | ![Overhang-aware SIMP topology optimization heatmap in Try It tab](docs/assets/02-topo-try-rosepine.png) |
| Press `M` (or run `parts measure`) to measure exact Cylinder–Cylinder pitch, coaxiality, Plane–Plane gaps, and web walls with one-click agent `Copy`. | Live overhang-aware topology optimization (`−52.3%` compliance, `0%` overhang violations) with `Apply to Build It` graded infill coupling. |

| Direct B-Rep Slicer & Exports · Build It (`Graphite`) | Articulated Mechanism & H8 FEA · Try It (`Gruvbox`) |
| :---: | :---: |
| ![Build It tab showing 256 mm build plate, magnified 4.5x toolpath detail, pre-warp, mouse ears, and export grid](docs/assets/03-build-v22-graphite.png) | ![Geared compliant latch at 45 degrees with live joint playback, XPBD motion check, and orthotropic H8 FEA](docs/assets/04-geared-latch-try-gruvbox.png) |
| Exact `G2`/`G3` bore arcs, 4.5× magnified toolpath lens, `Pre-warp` & `Mouse ears` toggles, one-click `Export G-code` & `Drawing PDF`, and full BOM. | Live joint playback (`Play`/`Pause`), 120 Hz XPBD kinematics, orthotropic XY/Z safety gauges, modal resonance (`f1`), and adjoint sensitivity levers. |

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
| `#APPROX!` | Approximate mesh input (`STL`/`3MF`) where `--require-exact` demands B-rep/STEP |

## Architecture

One workspace, one B-rep truth, one shared `wgpu` GPU device (`Gpu::try_from_wgpu` / `App::with_gpu`), zero runtime glue.

```mermaid
flowchart LR
  subgraph agents["Any Coding Agent / Terminal"]
    cli["parts CLI · JSON"]
    mcp["parts mcp · 12 tools"]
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

# Run the full clean-room hygiene, clippy, test & packaging gate (340 tests)
bash scripts/release-check.sh --skip-fmt
```

## Agent Automation

Every button in the desktop studio maps 1:1 to a scriptable CLI command with `--json` output and deterministic exit codes (`0` pass, `1` physical failure, `2` usage/parse error).

```sh
# 1. Teach Claude Code, Codex, OpenCode, Cursor, and .agents/ in one command (~1,819 tokens)
parts skill --install

# 2. Verify all physical rules & calibrated tolerances (CI exit code 1 on failure)
parts check samples/bearing-block.parts --json --strict

# 3. Inspect faces, external STEP features, or measure exact distances
parts inspect external-housing.step --features --json
parts measure samples/bearing-block.parts housing.mounts[left] housing.mounts[right] --json

# 4. Run multi-physics, adjoint design gradients, or overhang-aware topology opt
parts try samples/actuator-pod.parts --thermal --cfd --modal --drop 1.5 --gradients --json
parts optimize samples/bearing-block.parts --volfrac 0.45 --overhang 45 --json

# 5. Render headless PNGs, 3D spatial diffs, or ISO/ASME 2D shop drawings
parts render samples/bearing-block.parts --changes -o diff.png
parts drawing samples/servo-bracket.parts --paper a3 --projection third -o servo-bracket.pdf

# 6. Slice G-code, unfold sheet metal, export STEP AP242 / 3MF / URDF, or calibrate a printer
parts build samples/servo-bracket.parts --format gcode --scarf --pre-warp -o dist/
parts calibrate coupon --printer "Bambu P1S" --material PETG -o coupon.step

# 7. Expose all 12 tools over MCP stdio for chat-only hosts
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

## License

Copyright 2026 **Rutger De Maeyer**.

Licensed under the **Apache License, Version 2.0** — see [LICENSE](LICENSE) and [NOTICE](NOTICE) for details.
