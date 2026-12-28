# 04 — Physical Proof Engine (`parts-proof`) & Simulation (`parts-sim`)

## 1. `parts-proof` — "Unknown Never Becomes Pass"

Just as `tables` turns silent currency bugs into `#CUR!`, `parts-proof` turns silent physical failures into **10 hard, machine-readable diagnostics**. `parts check` exits `1` whenever any error diagnostic is present—making it a true CI gate for coding agents.

### 1.1 The 10 Core Diagnostics

| Code | Severity | Meaning & Required Fix Signal |
|---|---|---|
| `#UNIT!` | Error | Incompatible physical dimensions (e.g., mm + in, radial vs. diametral gap, force vs. pressure). |
| `#REF!` | Error | Missing, deleted, or ambiguous semantic face/edge reference (`housing.seat.rim`); prints available candidate names. |
| `#SOLID!` | Error | Non-manifold, open shell, inverted normals, self-intersection, or zero-thickness boolean. (Never masked by naive vertex welding!) |
| `#FIT!` | Error | Predicted printed clearance/interference interval falls outside the required mechanical fit for a mating part or bought SKU. Reports exact drawn Ø, predicted printed Ø, and target interval. |
| `#CAL!` | Error/Warn | Fit check requested without a valid calibration coupon for `(printer, nozzle, material, layer_height, bore_orientation)`. Refuses to invent fake offsets. |
| `#CLASH!` | Error | Unintended solid-to-solid interference volume (mm³) or kinematic swept collision, with exact `(part_a, part_b, xyz, volume_mm3)`. |
| `#WALL!` | Error | Wall thickness below process minimum (e.g., `< 2 × nozzle_width` or `< 1.8 mm` boss wall around a brass heat-set insert). |
| `#RETAIN!` | Error/Warn | Assembly insertion path is blocked, fastener lacks tool clearance (e.g., Allen key access), or a loose part can slide/fall out unconstrained. |
| `#STALE!` | Warning | Cached verification/simulation evidence belongs to an older feature-graph hash or superseded calibration coupon. |
| `#APPROX!` | Error/Warn | Exact analytic B-rep output or precision check requested on geometry that fell back to an approximate SDF/mesh representation. |

### 1.2 The `#FIT!` Currency Model & `parts calibrate`

**Core insight:** A drawn dimension (`Ø4.00 mm`) and a printed dimension (`Ø3.78 mm` horizontally in PETG on a 0.4 mm nozzle) are **two different currencies**. A physical calibration coupon is the **dated exchange rate**.

- **`parts calibrate --printer bambu-p1s --material petg --nozzle 0.4`:**
  1. Generates a fast (~5 minute, ~3 g) parametric test coupon containing vertical (Z) and horizontal (X/Y) test bores across M2–M6 + 608 bearing diameters, plus X/Y outer bosses and bridge gaps.
  2. Slices and prints (or exports 3MF) directly from `parts`.
  3. User measures with calipers and enters actual readings via `parts calibrate record`:
     ```toml
     # ~/.config/parts/calibrations/bambu-p1s-petg-04.toml (or pinned in project .parts.toml)
     printer = "bambu-p1s"
     material = "petg"
     nozzle_mm = 0.40
     measured_date = 2026-12-28
     xy_outer_offset_mm = +0.04
     vertical_bore_undersize_mm = -0.14   # ±0.04 mm repeatability
     horizontal_bore_undersize_mm = -0.22 # ±0.06 mm repeatability
     angled_bore_undersize_mm = -0.18
     ```
  4. `parts-proof` NEVER cross-inherits vertical bore calibration onto horizontal bores (`#CAL!` if missing).
  5. **Worst-case interval arithmetic:** Combines hardware manufacturer tolerance (e.g., SKF 608-2RS OD `22.000 +0.000/-0.009 mm`) with calibrated printer repeatability (`±0.04 mm`) so `parts check` reports the true `[min_gap, max_gap]` interval and flags `#FIT!` if the worst case binds or falls loose.
  6. **1-to-1 Bore Metrology Gate:** Extracts every analytic cylinder (and verifies with BVH axial/radial rays for imported meshes) so each `buy` hardware requirement matches one unique physical bore—preventing duplicate-matching bugs.

### 1.3 Assembly, Retention & Process DFM Checks
- **BVH Broad-Phase + Exact Narrow-Phase Clash:** Reports pairwise contact graph (`INTERSECTING`, `CONTACT`, `NEAR_GAP`, `DISJOINT`) with exact overlap mm³ and centroid coordinates.
- **Assembly Sequence & Tool Access (`#RETAIN!`):** Sweeps each component and fastener along its declared insertion axis to verify an unobstructed straight-line path and standard hex/screwdriver clearance.
- **FDM Printability Suite:** Exact overhang angle & area vs. build plate, unsupported island detection across sliced layer contours, bridge span length, bed-contact stability ratio, thin walls, and build-volume / bed-exclusion-zone checks.
- **CNC & Sheet-Metal DFM (Phase 4):** 3-axis / 5-axis tool accessibility rays, internal corner radius vs. endmill diameter, deep-pocket aspect ratio, and sheet-metal minimum bend radius / K-factor / hole-to-bend clearance.
- **Every check records provenance:** `exact` (analytic B-rep), `calculated` (deterministic numeric solver), `estimated` (heuristic/linear model), or `measured` (dated physical coupon).

---

## 2. `parts-sim` — Native Pure-Rust Physics & Print-Aware FEA (`Try It`)

`parts-sim` powers the **Try It** tab and `parts try` CLI with zero MuJoCo or CalculiX runtime dependencies.

### 2.1 Articulated Kinematics & Rigid-Body Dynamics
- **Phase 2 — Exact Kinematic Sweeps & Statics:**
  - Revolute (hinge), prismatic (slider), helical (screw), and cylindrical joint traversal with exact BVH swept-collision detection (`assert swing_clear(latch, body, 0..135 deg)`).
  - Center-of-mass + support-polygon tipping stability (`assert no_tipping(tilt: 15 deg)` or under external applied load).
  - Snap-fit / cantilever deflection & insertion-force estimation using beam mechanics + friction coefficient.
- **Phase 3 — Pure-Rust Interactive Rigid-Body Solver (XPBD + Featherstone):**
  - Fixed-timestep deterministic **Extended Position-Based Dynamics (XPBD)** with Featherstone articulated joint constraints, Coulomb contact friction, and gravity—running at 120 Hz directly in the Rune `Try It` viewport so users can drag latches, spin gears, push wheeled assemblies, and run scripted `try_it` pass/fail assertions (`expect latch_latches`, `expect gear_turns_freely`).
  - Optional CI cross-check against MuJoCo reference scenes in `tests/oracles/`.

### 2.2 Anisotropic 3D-Print-Aware FEA
Most desktop/AI stress checkers run isotropic linear-elastic FEA and give dangerously false confidence on 3D-printed parts (which break at ~35–55% lower tensile stress across Z layer lines than in XY).

- **Pure-Rust Matrix-Free Solver:**
  - Regular octree-adaptive **8-node / 20-node hexahedral (H8/H20)** layer-aligned voxel mesh (fast, zero tet-meshing failures, naturally aligned to print Z layers!) with option for boundary-conforming **10-node quadratic tetrahedra** on thin curved walls.
  - Matrix-free **Jacobi / Multigrid Preconditioned Conjugate Gradient (PCG)** in pure Rust (`rayon` parallelized) — sub-second sanity feedback on typical printed parts.
- **Orthotropic Print-Aware Constitutive Model:**
  - Consumes exact build orientation, wall count, infill percentage, and filament library (`PLA`, `PETG`, `ASA`, `PA12-CF`) from `parts-fab`.
  - Computes **separate XY in-plane vs. Z interlayer delamination safety factors** (Tsai–Wu / directional tensile criterion) plus optional long-duration creep knockdown factor (e.g., clips under constant static spring load).
- **Mandatory Engineering Honesty:**
  - Every FEA overlay and CLI report displays its mesh resolution, convergence residual, assumed boundary conditions, and explicit provenance tag (`estimated — linear orthotropic model; verify load-bearing parts physically`).
  - Calibrated continuously in CI against closed-form analytical solutions (cantilever beam, thick cylinder, plate with hole), CalculiX reference runs, and real physical break tests.
