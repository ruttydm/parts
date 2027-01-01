# `parts` Master Plan & Engineering Specifications

Date: 2026-12-29
Status: v8.0.0 — Deep continuum, aerospace & tribology physics
License: `Apache-2.0` (clean-room)
Linear project: [parts](https://linear.app/ginger-media/project/parts-c18e480d4824) (background research: `GIN-5817`)

## Reading Order

| # | Document | Purpose |
|---|---|---|
| 1 | [01-vision-and-principles.md](01-vision-and-principles.md) | Why we are building `parts`, the Omarchy "fix everything" vertical thesis, BYO-harness DNA, clean-room legal boundaries, and explicit non-goals. |
| 2 | [02-architecture-and-crates.md](02-architecture-and-crates.md) | The 7-layer vertical stack, 7-crate Cargo workspace, immutable content-hashed feature DAG, Rune GPU `Compositor` seam, and on-disk file/sidecar contract. |
| 3 | [03-geometry-kernel-and-dsl.md](03-geometry-kernel-and-dsl.md) | `parts-geom` (exact analytic + NURBS B-rep, persistent topological naming, STEP/3MF/DXF/URDF) and `parts-lang` (`.parts` declarative DSL, `must` proofs, Partdown 2 & STEP importers). |
| 4 | [04-physical-proof-and-try-it.md](04-physical-proof-and-try-it.md) | `parts-proof` (10 hard diagnostics, `#FIT!` currency & calibration coupons, BVH clash/retention) and `parts-sim` (XPBD/Featherstone kinematics, anisotropic print-aware FEA). |
| 5 | [05-brep-slicer-and-build-it.md](05-brep-slicer-and-build-it.md) | `parts-fab` (direct B-rep-to-G-code slicing with native `G2`/`G3` arcs, named-face seams, FEA reinforcement, printer dispatch, Open Hardware Pack BOM, optional DIYMapper/Abundance hook). |
| 6 | [06-ui-ux-and-cli-contract.md](06-ui-ux-and-cli-contract.md) | Calm Rune desktop review desk (`View` / `Code` / `Try It` / `Build It`), Omarchy live theme watch, spatial diffs, named-face pins, full CLI verb reference, JSON schemas, and MCP. |
| 7 | [07-roadmap-and-oracles.md](07-roadmap-and-oracles.md) | Object-driven vertical phases (Phase 0 → v1.0), physical print gates, and deterministic CI test oracles that make vertical ownership zero-maintenance for coding agents. |
| 8 | [08-vertical-integration-scenarios.md](08-vertical-integration-scenarios.md) | Concrete real-world scenarios, advantages, and honest trade-offs of a 100% pure-Rust vertical stack vs. glued external toolchains. |
| 9 | [09-hardware-ci-with-bowerbird.md](09-hardware-ci-with-bowerbird.md) | Hardware CI/CD examples combining `parts` with Bowerbird Ruby v2.1 (`ci/hardware-pr`, `factory/repair-part`, `ci/printer-matrix`, `release/pilot-print`) plus concrete `parts` self-CI oracles. |
| 10 | [10-physics-roadmap-and-multiphysics.md](10-physics-roadmap-and-multiphysics.md) | Phase 5 (`v2.0` / `M5`) multi-physics roadmap: toolpath-exact FEA, spool strength calibration, nonlinear/hyperelastic/contact, adjoint gradients & topology opt, `wgpu` LBM CFD + CHT + magnetics, GPU modal vibration & drop-test impact. |
| 11 | [11-v3-hardware-factory.md](11-v3-hardware-factory.md) | Phase 8 (`v3.0` / `M8`) hardware factory: 3-axis/3+2 CNC CAM & dexel simulation, Altintas chatter, KiCad ECAD–MCAD, 3D wire harnesses, `parts solve`, TPMS lattices, STEP decompiler, and `std/*` packs. |
| 12 | [12-v4-universal-product-compiler.md](12-v4-universal-product-compiler.md) | Phase 10 (`v4.0` / `M10`) universal product compiler: exact curved B-rep, physical metrology & `.parttest` TDD, 5-axis CAM / lathe / injection molds, circuits & Featherstone multibody, GPU aero/RF/optics, factory costing, and spatial PR packs. |
| 13 | [13-v6-frontier-multiphysics.md](13-v6-frontier-multiphysics.md) | M12 frontier multi-physics. The EV module, eight solver models, CLI and MCP contracts, diagnostic codes, measured oracles and qualification limits. |
| 14 | [14-v7-compliance-feel-lifecycle.md](14-v7-compliance-feel-lifecycle.md) | M13 engineering reference. Field Synth, ten engines, diagnostic codes, Wave 3B interfaces, oracle measurements and qualification limits. |
| 15 | [15-v8-deep-continuum-physics.md](15-v8-deep-continuum-physics.md) | M15 engineering reference. Eight physics engines, CLI and MCP contracts, diagnostics, measured oracles, ten Frontiers assemblies and qualification limits. |

## Visual Mockups & Overview (`docs/mockups/`)

- [master-overview.html](mockups/master-overview.html) — Interactive 4-tab Master Overview, 7-layer vertical stack, feature map, 3-model council synthesis, and phased roadmap.
- [opus-5-6-mockup.html](mockups/opus-5-6-mockup.html) — Interactive WebGL Rune + Omarchy UI study (`cable-clip.parts`, Gruvbox / Catppuccin Latte / Rosé Pine / Tokyo Night).
- [astra-6-3-mockup.html](mockups/astra-6-3-mockup.html) — Interactive Rune + Omarchy review desk study (`bearing-block`, 608-2RS + M4 SHCS + bore-fit calibration + live check bar).
