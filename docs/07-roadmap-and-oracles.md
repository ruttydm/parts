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

### Phase 5 (`v2.0`) — Multi-Physics, GPU `wgpu` Solvers & Differentiable Inverse Design
*Supersede disconnected CAD/CAE/slicer incumbents (SolidWorks, Fusion, Ansys, nTop, MuJoCo, OrcaSlicer) with unified local physics and agent-readable gradients.* (Full spec: [10-physics-roadmap-and-multiphysics.md](10-physics-roadmap-and-multiphysics.md).)
- **Manufacturing-Native Mechanics:** Toolpath-exact anisotropic FEA (reading perimeters, gyroid walls, bridges, and Z-seams directly from `parts-fab`), `parts calibrate --strength` spool break coupons, print thermal warpage + inverse pre-warp compensation, `Tg` softening, creep & S-N fatigue.
- **Nonlinear & Contact Mechanics:** Total-Lagrangian TPU hyperelasticity, J2 plasticity, arc-length snap-fit buckling, and bolted flange torque-to-preload contact.
- **Inverse Physics for Coding Agents:** Matrix-free adjoint gradients (`parts try --gradients --json`) + `wgpu` manufacturing-aware topology/lattice optimization (`parts optimize`) respecting `<= 45°` print overhangs & 3-axis CNC access.
- **GPU Multi-Physics:** Shared `wgpu` D3Q19 Lattice-Boltzmann CFD, conjugate heat transfer (electronics cooling + `Tg` guards), 3D FEMM-class magnetostatics, analytic B-rep contact dynamics, GPU modal vibration (`f1..f10`), explicit 1.5 m drop-test impact, and 1,000-sample Monte Carlo tolerance yield.
- **Exit Gate:** Agent-optimized, thermally/structurally verified, inverse-warped, sliced, and physically tested forced-air electronics enclosure + actuator housing matching predicted break load, junction temperature, resonance, and drop survival.

---

## 3. Linear Build Plan (`parts` Project)

Tracked in Linear under team `GIN`, project **[parts](https://linear.app/ginger-media/project/parts-c18e480d4824)** (6 milestones, 6 parent epics, 27 estimated sub-issues = **151 story points**, full `blocks` dependency DAG):

| Milestone (Target) | Parent Epic | Sub-Issues (Estimate · Blocked By) |
|---|---|---|
| **Research** | `GIN-5817` | LLM-driven CAD ecosystem map & 54-tool dataset (`ginger-hq#39`, Done/In Review) |
| **M0 · Rune GPU Viewport** (`2027-01-11`) | `GIN-5818` *(Done)* | **`GIN-5823`** P0.1 Workspace & Bowerbird CI (`3 pt`) → **`GIN-5824`** P0.2 Rune `wgpu` 3D & face picking (`5 pt`, ← `5823`) → **`GIN-5825`** P0.3 Omarchy live theme & shell (`3 pt`, ← `5824`), **`GIN-5826`** P0.4 Drop-in STEP/3MF/STL viewer (`3 pt`, ← `5824`), **`GIN-5827`** P0.5 Headless `parts render` + `rune-headless` oracle (`3 pt`, ← `5824`, `5825`) |
| **M1 · v0.1 Bearing Block & Review Desk** (`2027-02-22`) | `GIN-5819` *(← `5818`)* | **`GIN-5828`** P1.1 `parts-geom` analytic B-rep core (`8 pt`) → **`GIN-5829`** P1.2 OCCT STEP CI oracle (`3 pt`, ← `5828`), **`GIN-5830`** P1.3 `parts-lang` `.parts` DSL + Partdown 2 (`5 pt`, ← `5828`), **`GIN-5831`** P1.4 `parts-proof` v0.1 diagnostics (`5 pt`, ← `5828`, `5830`) → **`GIN-5832`** P1.5 Review Desk `Code` tab, Spatial Diff, pins, sliders+Keep (`5 pt`, ← `5827`, `5830`, `5831`) → **`GIN-5833`** P1.6 CLI/Skill/MCP, 50-task benchmark & Bearing Block print (`3 pt`, ← `5832`) |
| **M2 · v0.2 Enclosure, `#FIT!` & B-Rep Slicer** (`2027-04-30`) | `GIN-5820` *(← `5819`)* | **`GIN-5834`** P2.1 Open Hardware Pack + `parts calibrate` + `#FIT!`/`#CAL!` (`5 pt`), **`GIN-5835`** P2.2 `#RETAIN!`/`#APPROX!`/islands + MARB CI oracle (`5 pt`) → **`GIN-5836`** P2.3 Direct B-Rep Slicer MVP (`G2`/`G3` arcs, named seams) + G-code oracle (`8 pt`, ← `5834`, `5835`) → **`GIN-5837`** P2.4 `Build It` G-code viewer, Bambu/Klipper dispatch, provider seam & 20-print gate (`5 pt`, ← `5836`) |
| **M3 · v0.5 Try It Physics & Anisotropic FEA** (`2027-08-31`) | `GIN-5821` *(← `5820`)* | **`GIN-5838`** P3.1 `parts-geom` general 3D booleans, threads, lofts, shells + 5k OCCT oracle (`8 pt`) → **`GIN-5839`** P3.2 `parts-sim` XPBD/Featherstone kinematics (`5 pt`, ← `5838`), **`GIN-5840`** P3.3 Anisotropic print-aware FEA + CalculiX oracle (`8 pt`, ← `5838`) → **`GIN-5841`** P3.4 FEA-to-Slicer loop, tree supports, animated guide & mechanism gate (`5 pt`, ← `5840`) |
| **M4 · v1.0 NURBS, CNC/Sheet & Release** (`2027-12-31`) | `GIN-5822` *(← `5821`)* | **`GIN-5842`** P4.1 Trimmed NURBS, variable rolling-ball fillets & STEP AP242 (`8 pt`), **`GIN-5843`** P4.2 CNC 3/5-axis, ISO 286, sheet-metal DXF & URDF (`5 pt`) → **`GIN-5844`** P4.3 v1.0 release, Bowerbird hardware CI templates, installers & `crates.io` (`3 pt`, ← `5842`, `5843`) |
| **M5 · v2.0 Multi-Physics & Inverse Design** (`2028-06-30`) | `GIN-5845` *(← `5822`)* | **`GIN-5846`** P5.1 Toolpath-exact anisotropic FEA, spool break calibration & warpage/pre-warp (`8 pt`), **`GIN-5847`** P5.2 Nonlinear/hyperelastic FEA, snap-fit buckling & bolted contact (`8 pt`) → **`GIN-5848`** P5.3 Adjoint gradients (`--gradients --json`) & manufacturing-aware topology opt (`8 pt`, ← `5846`, `5847`); **`GIN-5849`** P5.4 `wgpu` LBM CFD, CHT electronics cooling & 3D magnetostatics (`8 pt`); **`GIN-5850`** P5.5 Analytic B-rep contact dynamics, actuators, GPU modal vibration, drop-test impact & Monte Carlo tolerances (`8 pt`) |
