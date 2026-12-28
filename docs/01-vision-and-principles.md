# 01 — Vision, Philosophy & Clean-Room Boundaries

## 1. The Thesis

> **Your agent designs it. `parts` proves whether it fits, shows you exactly what changed, simulates how it works, and slices it straight from exact geometry to your printer.**

In December 2026, LLM-driven mechanical design hit an unmistakable inflection point:
- Frontier models writing programmatic CAD crossed **91.4%** on single-part benchmarks (BenchCAD 2.1).
- Yet **iterative editing** still collapses to **39.7%–44.4%** (Parametric CAD Bench V3), largely due to fragile face/edge selectors and opaque kernel errors.
- **Multi-part assemblies** still fail roughly half of all interfaces (MARB v0.9: 35–50 clipping interferences, 30–50 mm positional drift).
- And the #1 real-world maker complaint across Claude 3D Builds and every AI-CAD tool is **"looks great in the viewer, binds or breaks on the printer"**—because nominal CAD sizes ignore printer XY shrinkage, bore orientation (`Vertical` vs `Horizontal`), hardware tolerances, and FDM Z-layer delamination.

Meanwhile, the first wave of open-source Claude 3D Builds clones (`open-maker`, `outprinted`, `open3dbuilds`, `SOMA`, `form-studio`, `parcad`) repeated the same architectural mistakes:
1. Heavy Electron/WebView/Three.js shells or browser-only sandboxes.
2. Embedded chat sidebars and API-key config that fight the user's real coding harness.
3. Fragile runtime glue across 4–6 external runtimes (`Python` + `uv` + `OCCT` + `OrcaSlicer` + `MuJoCo` + `CalculiX`), losing face identity, units, and tolerances at every process boundary.
4. AGPL-3.0 / GPL-3.0 licensing that blocks broad ecosystem and corporate adoption.

`parts` fixes the whole vertical experience cohesively—in the spirit of **Omarchy** and **`tables`**.

---

## 2. The Omarchy "Fix Everything" Vertical Mentality

Conventional software advice says: *"Never write your own geometry kernel, physics engine, FEA solver, or slicer—wrap existing C++/Python tools to save maintenance."*

In the era of frontier coding agents (Astra 6.3, Opus 5.6, Neon) paired with deterministic mathematical test oracles, that trade-off has **inverted**:
- **Glued wrappers are high-maintenance.** Every boundary between Python, OCCT, STL meshes, OrcaSlicer CLI flags, MuJoCo XML, and Three.js introduces packaging failures, OS differences, serialization bugs, and—worst of all—**destroyed geometry metadata**.
- **Pure-Rust vertical subsystems backed by automated CI oracles are low-maintenance.** When the geometry kernel, DSL, proof engine, simulator, slicer, and `wgpu` viewport live in one Cargo workspace and share one immutable entity ID system, coding agents can fix root causes end-to-end across layers and prove every fix automatically against deterministic CI oracles (`OCCT` STEP round-trip tests, `MARB` assemblies, analytical FEA equations, G-code kinematic bounds, `rune-headless` pixel tests, and real printed coupons).

### Vertical Synergies Glued Tools Physically Cannot Achieve

1. **Direct B-Rep-to-G-Code Slicing:** Traditional 3D printing throws away exact analytic cylinders/arcs into faceted STLs, then asks the slicer to guess arcs back out. Because `parts-geom` and `parts-fab` live in the same binary, `parts` slices exact analytic circles straight into native `G2`/`G3` arcs, places Z-seams by semantic face name (`seam away from housing.front`), and applies per-bore printer compensation directly to each calibrated hole.
2. **Anisotropic FEA ↔ Slicer Closed Loop:** Traditional FEA assumes isotropic blocks of plastic, lying about 3D prints that snap along Z layer lines. Because `parts-sim` sees the exact layer orientation, perimeter wall count, and infill density from `parts-fab`, stress checks model real FDM anisotropy—and `parts-fab` can reinforce high-stress regions or reorient parts for load strength automatically.
3. **Unbroken Identity From Source Line to Physical Print:** One stable semantic ID (`housing.seat`) flows unbroken from line 14 of `bearing-block.parts` → analytic cylinder in `parts-geom` → `#FIT!` tolerance interval in `parts-proof` → 3D review pin in `parts-view` → per-hole perimeter offset in `parts-fab` G-code.

---

## 3. Core Product Principles (`tables` DNA)

1. **Bring Your Own Harness (BYO-Agent):** Zero embedded chat UI, zero API keys, zero model picker. Users keep their terminal/editor harness (Claude Code, OpenCode, Codex, T3 Code, Cursor). One command installs the agent skill (`parts skill --install`); `parts mcp` serves chat-only clients without a terminal.
2. **Review Desk, Never a CAD Editor:** Humans do not draw sketches or click constraint icons in `parts`. The agent edits plain files on disk; `parts` gives the human calm, instant, high-trust visual inspection, spatial diffs, live preview sliders, physical proofs, simulation, and build execution.
3. **Your Files, In Place:** Source files (`.parts`) stay pure, readable, and Git-friendly. Camera bookmarks, visibility states, and review pins live in clean TOML sidecars (`.view.toml`, `.build.toml`) written via `toml_edit` so diffs stay minimal.
4. **Drawn Size ≠ Printed Size (`#FIT!`):** Just as `tables` refuses to add USD and EUR (`#CUR!`), `parts` treats nominal CAD geometry and printed physical size as distinct units bridged by a dated printer/material/bore-orientation calibration coupon (`parts calibrate`). **Unknown never becomes pass.**
5. **Last Good Solid Stays Up:** While an agent is mid-edit or introduces a syntax/geometry error, the desktop window keeps the last valid 3D model visible with a crisp inline error banner—never a blank crash screen.
6. **Sliders Try, `Keep` Writes:** Dragging a parameter slider updates the 3D viewport locally in milliseconds without burning LLM tokens. Clicking `Keep` performs a surgical single-value update in the source file and touches nothing else.
7. **One Renderer Everywhere:** Desktop 120 Hz `wgpu` rendering and headless `parts render --changes` PNGs run the exact same `parts-view` shaders—so the coding agent sees the exact annotated geometry, diff colors, and heatmaps that the human sees.
8. **Omarchy Native, Cross-Platform Clean:** On Omarchy Linux, `parts` automatically follows desktop theme colours, system monospace font, and Hyprland corner rounding with zero configuration. Elsewhere (macOS, Windows, standard Linux) it provides crisp native light and dark themes.

---

## 4. Clean-Room Legal & Licensing Boundaries

- **License:** Dual-licensed **`MIT OR Apache-2.0`** across every crate in the workspace—matching Rust, Rune (`anomalyco/rune`), and modern open engineering libraries, and maximizing adoption by solo makers, open-source agent harnesses, and commercial hardware teams.
- **Do NOT fork `tables`:** Upstream `taylorotwell/tables` carries no open-source license. Do not copy upstream files (`ui.rs`, `theme.rs`, `sync.rs`, `agent.rs`, `mcp.rs`). Write `parts` cleanly from scratch (reusing only the proven architectural patterns and, if desired, Rutger's solely authored Omarchy color-watching logic written fresh for `parts`).
- **Zero GPL/AGPL Runtime Dependencies:** Do not copy, link, or vendor GPL-3.0 or AGPL-3.0 projects (`sculta`, `OpenSCAD`, `FreeCAD`, `Open Maker`, `Kiln`, `OrcaSlicer`). External tools may only be called as out-of-process **CI/dev comparison oracles** in `tests/oracles/` that never ship in `parts`.

---

## 5. Explicit Non-Goals

To stay razor-sharp and fast, `parts` intentionally does **not** include:
- A built-in LLM chat panel, prompt box, API key manager, or cloud account login.
- Interactive 2D sketching, constraint icons, or mouse-driven CAD modeling ribbons.
- Character sculpting, organic VFX animation, rigging, or photorealistic ray-traced path-tracing (that is Blender's job).
- Cloud-locked geometry kernels or mandatory network calls (100% offline-first by design).
