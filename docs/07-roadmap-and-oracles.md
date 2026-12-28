# 07 — Object-Driven Roadmap & CI Oracle Strategy

## 1. Zero-Maintenance Through Automated Oracles

Building a 100% vertically integrated pure-Rust CAD stack succeeds when **every layer has an automated, objective CI oracle written BEFORE or WITH the feature**. Coding agents (Astra 6.3, Opus 5.6, Neon) can then iterate autonomously against failing tests without human babysitting:

| Subsystem | Automated CI Oracle (Lives in `tests/oracles/`, Never Shipped) | Pass Criterion |
|---|---|---|
| **`parts-geom` (B-rep & STEP)** | Export STEP AP214/AP242 → headless **OpenCASCADE (OCCT)** reimport check + growing 5,000-case parametric conformance corpus (BenchCAD / Springcraft-class). | Solid count exact, watertight valid B-rep, volume `±0.01%`, bbox `±0.01 mm`, bore Ø `±0.005 mm`. |
| **`parts-lang` (DSL & Agent UX)** | 50+ create-and-edit benchmark tasks run with frontier coding agents comparing `.parts` vs `build123d` on first-pass success, edit survival, and token spend. | `.parts` beats `build123d` on create-and-edit accuracy and uses fewer tokens. |
| **`parts-proof` (Assemblies & Fits)** | **MARB** (101-part mechanical assembly grader) + synthetic clash/retention/bore-orientation fixtures + real caliper-measured calibration coupons. | Zero false passes on `#FIT!`/`#CLASH!`/`#CAL!`; 100% match on reference assembly gates. |
| **`parts-sim` (Physics & FEA)** | Analytical closed-form mechanics (Euler–Bernoulli/Timoshenko beams, Lamé cylinders, Kirsch plate-with-hole) + **CalculiX** differential checks + real broken printed test bars. | Within `<5%` of analytical stress/deflection benchmarks; directional Z-failure matches real break orientation. |
| **`parts-fab` (Direct B-Rep Slicer)** | Pure-Rust G-code kinematic/bounds/collision verifier + **OrcaSlicer** differential metric checks + real physical prints on Bambu/Klipper printers. | Zero out-of-bounds/flow violations; physical printed dimensions match calibrated targets on first print. |
| **`parts-view` & `parts-cli` (UI)** | **`rune-headless`** pixel-diff and element-tree UI test suite across all 4 tabs and Omarchy themes (Gruvbox, Catppuccin Latte, Rosé Pine, Tokyo Night). | Zero panics, deterministic PNG hashes, 100% keyboard & pin interaction coverage. |

---

## 2. Object-Driven Vertical Delivery Sequence

Every phase must **ship a working binary and physically print/measure a real mechanical object** before widening mathematical scope.

### Phase 0 — Rune GPU 3D Viewport & Omarchy Foundation (Weeks 1–2)
*De-risk the single UI platform unknown first: depth-buffered 3D `wgpu` rendering inside Rune.*
- Initialize clean-room 7-crate Cargo workspace (`MIT OR Apache-2.0`, `edition = "2024"`).
- Prove `Gpu::try_from_wgpu` + `App::with_gpu` + `Compositor` + `El::effect` with a depth-buffered PBR + analytic-edge + offscreen face-ID picking pass in `parts-view`.
- Implement clean-room Omarchy live theme/font/corner watcher + calm sidebar + `View` shell.
- Prove **identical pixels** between the ThinkPad desktop window and `parts render` (`rune::render::Offscreen`) + `rune-headless` UI test.
- Load and inspect raw `.stl` / `.3mf` / analytic `.step` solids with orbit, section cut, and click-to-measure.
- **Exit Gate:** Smooth 60/120 fps on ThinkPad, working face picking, live Omarchy theme switching, identical headless PNGs.

### Phase 1 (`v0.1`) — Bearing Block & The Review Desk (Weeks 3–8)
*First end-to-end agent-designed, reviewed, diffed, and physically printed object.*
- **`parts-geom` v0.1:** Exact analytic solid kernel core (planes, cylinders, cones, spheres, tori; 2D planar booleans; extrude/revolve/2D-axis booleans; constant fillets; persistent face naming; native STEP AP214 & 3MF export) validated continuously by the OCCT STEP round-trip CI oracle. *(Optional dev-only shadow comparison against `springrep` during bring-up.)*
- **`parts-lang` v0.1:** Full `.parts` parser, unit typechecker (`#UNIT!`), bounded `param` sliders, `buy` hardware refs, inline `must` proofs, content-hashed incremental DAG, Partdown 2 importer.
- **`parts-proof` v0.1:** `#UNIT!`, `#REF!`, `#SOLID!`, `#CLASH!`, `#WALL!` + basic overhang check.
- **Desktop + CLI v0.1:** `View` + `Code` tabs (code↔face highlight), **3D Spatial PR Diff** (`parts render --changes`), named-face 3D review pins (`parts notes`), `Sliders try · Keep writes`, last-good-solid preservation, `parts check`, `parts diff`, `parts inspect`, `parts skill --install`, `parts mcp`.
- **Exit Gate:** Physically print and measure the **608-2RS Bearing Block**; run the 50-task create-and-edit agent benchmark against `build123d` and verify `.parts` wins on edit survival and token efficiency.

### Phase 2 (`v0.2`) — Electronics Enclosure, `#FIT!` Calibration & Direct B-Rep Slicer MVP (Months 2–4)
*Solve "looks great in viewer, fails on the printer" permanently.*
- **`parts calibrate` + `#FIT!` / `#CAL!`:** Calibration coupon generator, caliper recorder, `Vertical`/`Horizontal`/`Angled` bore-undersize model, worst-case tolerance stackup against Open Hardware Pack SKUs (`hardware-packs/core-metric/`).
- **`parts-proof` v0.2:** Assembly insertion-path & fastener tool-access verification (`#RETAIN!`), layer-contour island & bridge checks, MARB benchmark integration.
- **`parts-fab` v0.1 (Direct B-Rep Slicer MVP):** Exact B-rep plane slicing with native `G2`/`G3` arcs, variable-width perimeters, named-face seam placement, grid/gyroid infill, basic supports, multi-plate nesting, bed exclusion zones, exact grams/time costing, live G-code toolpath preview in `Build It`, and direct Bambu LAN / Klipper Moonraker dispatch.
- **Optional Provider Protocol (`parts.provider/v1`):** Clean offline-first seam for external Hardware Pack registries (DIYMapper) and build-bundle fulfillment (Abundance).
- **Exit Gate:** Print **20 real multi-part designs** (starting with a multi-fastener electronics enclosure with brass heat-set inserts, PCB standoffs, and snap lid) sliced natively by `parts-fab` — all 20 fit on the first print with zero filing.

### Phase 3 (`v0.5`) — Articulated Mechanism, `Try It` Physics & Anisotropic FEA (Months 5–9)
*Complete Claude 3D Builds parity and surpass it on real engineering honesty.*
- **`parts-geom` v0.5:** Full general 3D analytic booleans, helical sweeps/threads, lofts, shelling, multi-edge constant/variable fillets.
- **`parts-sim` v0.5 (`Try It`):**
  - Exact kinematic sweeps + tipping stability + interactive fixed-step **XPBD / Featherstone** articulated rigid-body solver in the Rune viewport.
  - Pure-Rust **anisotropic print-aware FEA** (layer-aligned adaptive H8/H20 solver modeling XY vs. Z-layer delamination + infill + creep), verified against analytical mechanics, CalculiX oracles, and real physical break tests.
- **`parts-fab` v0.5:** FEA-informed auto-orientation & local stress-zone wall/infill reinforcement, tree supports, scarf seams, multi-material purge modeling, animated step-by-step assembly guide + A4 PDF export.
- **Exit Gate:** Design, simulate, stress-test, slice, and print a working **articulated compliant/hinged mechanism** (e.g., desk cable clip + geared latch) where motion, break-load estimate, and first-print clearances all hold up physically.

### Phase 4 (`v1.0`) — Full NURBS, CNC / Sheet Metal & Production Polish (Months 10–18)
*True vertical CAD platform for makers and hardware teams.*
- **`parts-geom` v1.0:** Trimmed NURBS surfaces, general surface–surface intersections, full rolling-ball variable fillets, STEP AP242 PMI/metadata round-trip, zero shadow dependencies.
- **`parts-proof` + `parts-fab` v1.0:** 3-axis / 5-axis CNC accessibility DFM & ISO 286 metal fits, sheet-metal bend/unfold/K-factor + DXF flat patterns, 1:1 printable cut templates, URDF robotics export, cross-platform installers (Omarchy AUR/script, macOS `.app`, Windows `.msi`, `cargo install parts-cli`).
- **Exit Gate:** Zero external runtime dependencies across all default print, sheet, and CNC inspection workflows; public v1.0 release under `MIT OR Apache-2.0`.

---

## 3. Initial Linear Project Breakdown (`parts`)

Tracked in Linear under team `GIN`, project **[parts](https://linear.app/ginger-media/project/parts-c18e480d4824)**:
- **`GIN-5817`** (Research): LLM-driven CAD design ecosystem map & tool inventory (complete; PR `ginger-hq#39`).
- **`GIN-5818`** (Phase 0 · Todo): Rune `App::with_gpu` + `Compositor` depth-buffered 3D viewport, face picking, Omarchy theme & headless PNG parity.
- **`GIN-5819`** (Phase 1 · `v0.1`): `parts-geom` analytic core + `parts-lang` `.parts` DSL + `View`/`Code` Review Desk + Spatial Diff + Named-Face Pins + CLI/Skill/MCP.
- **`GIN-5820`** (Phase 2 · `v0.2`): `parts calibrate` + `#FIT!`/`#CAL!`/`#RETAIN!` proof engine + Direct B-Rep Slicer MVP (`parts-fab`) + Open Hardware Pack BOM.
- **`GIN-5821`** (Phase 3 · `v0.5`): `parts-sim` (`Try It`: XPBD/Featherstone kinematics + anisotropic print-aware FEA) + FEA-to-Slicer loop.
- **`GIN-5822`** (Phase 4 · `v1.0`): Full NURBS/variable fillets, STEP AP242, CNC & sheet-metal DFM, cross-platform packaging.
