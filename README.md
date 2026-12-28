# parts

**A small, quick, native 3D studio for your CAD files.**
One pure-Rust + [Rune](https://github.com/anomalyco/rune) app for the desktop (review, try, build), one command for whatever coding agent you already use, and every millimeter and clearance kept straight.

> **Status:** Planning & architecture complete (2026-12-28). Implementation begins at Phase 0.
> **License:** Dual-licensed `MIT OR Apache-2.0` (clean-room from scratch).
> **Linear project:** [parts](https://linear.app/ginger-media/project/parts-c18e480d4824) (related research: `GIN-5817`).

## What `parts` Is

`parts` is an open-source, **100% vertically integrated**, local-first CAD compiler, physical proof engine, simulator, B-rep slicer, and review desk built in pure Rust with Omarchy desktop theming.

- **Bring your own harness.** No chat sidebar, no API keys, no model picker, no 200-button CAD ribbon. Use Claude Code, OpenCode, Codex, T3 Code, or Cursor in your terminal beside `parts`. One command teaches your agent: `parts skill --install` (plus `parts mcp` for chat-only hosts).
- **Review-only calm desktop.** Your files stay in place on disk. When an agent edits `clip.parts`, the window updates live—keeping the last good solid on screen if the file has a syntax error. Drop review pins onto named faces (`latch.lip`, `housing.seat`), scrub 3D spatial diffs, drag sliders to preview (`Keep` writes one number back), test motion/stress in **Try It**, and slice/export/print in **Build It**.
- **Unknown never becomes pass.** Ten hard physical diagnostics (`#UNIT!`, `#REF!`, `#SOLID!`, `#FIT!`, `#CAL!`, `#CLASH!`, `#WALL!`, `#RETAIN!`, `#STALE!`, `#APPROX!`). Drawn size and printed size are treated as different currencies; a printed calibration coupon (`parts calibrate`) is the dated exchange rate.
- **Zero external runtime dependencies.** One pure-Rust binary: own exact B-rep kernel (`parts-geom`), own typed declarative DSL (`parts-lang`), own proof engine (`parts-proof`), own articulated physics + print-aware anisotropic FEA (`parts-sim`), own direct B-rep-to-G-code slicer (`parts-fab`), and one shared `wgpu` renderer (`parts-view`) driving both the 120 Hz desktop viewport and headless `parts render --changes` PNGs. External tools (`OCCT`, `CalculiX`, `OrcaSlicer`, `MARB`, physical prints) serve strictly as **automated CI test oracles**, never runtime glue.
- **Omarchy native.** Follows your desktop's colours, monospace font, and Hyprland corner rounding live, with clean light/dark defaults on macOS and Windows.

## Documentation & Master Plan

Start at [docs/README.md](docs/README.md) or jump straight to any subsystem specification:

1. **[Vision, Philosophy & Clean-Room Boundaries](docs/01-vision-and-principles.md)** — The Omarchy "fix everything" vertical thesis, BYO-harness design, why pure-Rust vertical integration beats glued wrappers in 2026, clean-room MIT/Apache-2.0 rules, and explicit non-goals.
2. **[Master Architecture & 7-Crate Workspace](docs/02-architecture-and-crates.md)** — Full 7-layer vertical stack, Cargo workspace layout, content-hashed incremental feature DAG, Rune `Gpu::try_from_wgpu` / `App::with_gpu` / `Compositor` seam, and on-disk file/sidecar contract.
3. **[Geometry Kernel (`parts-geom`) & DSL (`parts-lang`)](docs/03-geometry-kernel-and-dsl.md)** — Analytic + NURBS B-rep kernel, persistent topological naming from line 1, STEP AP214/AP242 & 3MF I/O, OCCT CI oracle, `.parts` language grammar (<2k tokens), inline `must` proofs, and Partdown 2 / STEP importers.
4. **[Physical Proof Engine (`parts-proof`) & Simulation (`parts-sim`)](docs/04-physical-proof-and-try-it.md)** — All 10 hard physical diagnostics, `#FIT!` currency & `parts calibrate` coupons (`Vertical`/`Horizontal`/`Angled` bores), BVH clash/retention verification (MARB oracle), XPBD/Featherstone kinematics, and anisotropic FDM-aware FEA.
5. **[Direct B-Rep Slicer & Fabrication (`parts-fab`)](docs/05-brep-slicer-and-build-it.md)** — Slicing exact analytic B-rep curves straight to `G2`/`G3` arcs, named-face seam placement, FEA-informed infill/orientation, direct printer dispatch, Open Hardware Pack BOM spec, and optional offline-first DIYMapper / Abundance bridge.
6. **[Desktop UI, Omarchy Theming & CLI/MCP Contract](docs/06-ui-ux-and-cli-contract.md)** — The 4-tab review desk (`View`, `Code`, `Try It`, `Build It`), spatial PR diffs, named-face 3D pins, Omarchy live theme watcher, complete CLI verb reference, JSON schemas, and `parts skill --install` / `parts mcp`.
7. **[Object-Driven Roadmap & CI Oracle Strategy](docs/07-roadmap-and-oracles.md)** — Phased vertical delivery (Phase 0 Rune 3D viewport spike → Bearing block → Electronics enclosure → Articulated mechanism → Full NURBS/CNC/sheet v1.0), physical print gates, and zero-maintenance CI oracle harnesses.
8. **[Real-World Vertical Integration Scenarios & Trade-offs](docs/08-vertical-integration-scenarios.md)** — Concrete end-to-end scenarios showing what owning every layer unlocks (and the honest costs it imposes).
9. **[Hardware CI/CD With Bowerbird & Self-CI Oracles](docs/09-hardware-ci-with-bowerbird.md)** — Complete Bowerbird Ruby v2.1 hardware pipelines (`ci/hardware-pr`, `factory/repair-part`, `ci/printer-matrix`, `release/pilot-print`) and deterministic `parts` self-CI oracle suites.
10. **[Multi-Physics Roadmap & Differentiable Design (`v2.0` / `M5`)](docs/10-physics-roadmap-and-multiphysics.md)** — Five-tier physics moat superseding disconnected CAD/CAE incumbents: toolpath-exact FEA, spool break calibration, nonlinear/hyperelastic/contact, adjoint agent gradients (`--gradients --json`), `wgpu` LBM CFD + CHT + magnetostatics, modal vibration, and drop-test impact.
11. **[Interactive Visual Mockups & Architecture Overview](docs/mockups/)** — Self-contained HTML prototypes: [Master Overview & Feature Map](docs/mockups/master-overview.html), [Desktop UI Study A (cable-clip.parts)](docs/mockups/opus-5-6-mockup.html), and [Desktop UI Study B (bearing-block)](docs/mockups/astra-6-3-mockup.html).

## Package & Binary Naming

- **Binary / CLI:** `parts`
- **crates.io package:** `parts-cli` (binary name `parts`, since `parts` on crates.io is an occupied placeholder)
- **Workspace crates:** `parts-geom`, `parts-lang`, `parts-proof`, `parts-sim`, `parts-fab`, `parts-view`, `parts-cli`
