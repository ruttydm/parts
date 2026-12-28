# 03 — Geometry Kernel (`parts-geom`) & Declarative DSL (`parts-lang`)

## 1. `parts-geom` — Exact Pure-Rust B-Rep Kernel

`parts-geom` is built from scratch in safe Rust (`#![forbid(unsafe_code)]`) with zero C++ or OCCT runtime dependencies. Every operation either returns a **topology-verified exact B-rep solid** or a structured diagnostic error—never silent corrupted geometry.

### 1.1 Mathematical Representation
- **Exact Topology (Half-Edge / Radial-Edge B-Rep):**
  - `Solid` → `Shell` (outer + void cavities) → `Face` → `Loop` (outer + inner holes) → `CoEdge` / `Edge` → `Vertex`.
  - Every closed manifold solid enforces Euler–Poincaré invariants, consistent outward face orientation, and watertight edge sharing (exactly 2 oriented co-edges per manifold edge).
- **Exact Surfaces (Analytic Fast-Path + General NURBS):**
  - **Tier 1 (Exact Analytic Quadrics — zero approximation):** `Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `ExtrudedCurve`, `RevolvedCurve`.
  - **Tier 2 (General Freeform):** Trimmed rational B-spline surfaces (`NURBS`) and curves (`NURBS` / `Line` / `Circle` / `Ellipse` / `Helix`) for lofts, complex sweeps, variable fillets, and imported STEP surfaces.
  - Analytic-vs-analytic intersections use closed-form exact solvers first (e.g., plane–cylinder → line/circle/ellipse, cylinder–cylinder → analytic curve or exact intersection spline) before invoking general surface–surface marching.
- **Persistent Topological Naming (Day-1 Architecture):**
  - Every feature emits deterministic semantic tags (`FeaturePath`, e.g., `housing.seat.bore`, `plate.mounts[left].rim`, `latch.lip`).
  - Each `Face` and `Edge` stores immutable lineage metadata `(creator_node, semantic_role, split_index, history_chain)`.
  - When a boolean splits a face into two pieces, lineage propagates explicitly; if a downstream selector becomes ambiguous, `parts-geom` raises `#REF!` with the exact candidate face IDs rather than silently attaching a fillet or mate to the wrong face.
- **Modeling Operations:**
  - **2D Profiles & Booleans:** Planar exact curves (lines, tangent arcs, circles, slots, polygons, splines), 2D offset, 2D fillet/chamfer, exact planar arrangement booleans (`union`, `diff`, `intersect`).
  - **3D Features:** `extrude`, `revolve`, `sweep` (path + helical threads), `loft`, `pattern_linear`, `pattern_radial`, `mirror`, `draft`, `shell` (constant & per-face thickness), `rib`, `boss`, `snap_clip`.
  - **3D Booleans:** Exact B-rep `union`, `subtract`, `intersect`, `split`, and `imprint` (preserving coincident face boundaries for multi-material assemblies).
  - **Edge Blends:** Constant-radius and variable-radius rolling-ball `fillet` and `chamfer` with multi-edge corner patches.
  - **Implicit / SDF Co-Engine (Explicitly Typed):** Exact signed-distance fields strictly for gyroid/TPMS lattices, ergonomic grips, and fast distance/clearance fields—never silently disguised as exact NURBS B-rep (raises `#APPROX!` if exact STEP is demanded from an implicit-only solid).
- **Adaptive Watertight Tessellation:**
  - Generates watertight triangle meshes on demand with explicit chord-error (`<= 0.02 mm` preview / `<= 0.005 mm` high-precision) and angular bounds, preserving `(face_id, analytic_surface_ref)` per triangle so picking, DFM heatmaps, and bore metrology stay exact.
- **Native Interop Codecs (Zero External Libs):**
  - **STEP AP214 & AP242** read + write (analytic quadrics, NURBS, colors, assembly transforms, semantic face names).
  - **3MF** read + write (multi-body assemblies, colors, materials, print metadata, calibrated scale).
  - **STL** (binary/ASCII watertight export/import), **DXF / SVG** (2D profiles, sheet flat patterns, orthographic blueprints), **URDF** (robotic links & joints).

### 1.2 Vertical Kernel Verification & Rollout Discipline
- `parts-geom` defines its complete versioned `Kernel` trait on day 1.
- During early bring-up (Phase 1), `parts-geom` can optionally cross-check or shadow-compare against `springrep` (MIT/Apache-2.0 safe Rust) *only* in dev/test builds while implementing each native operation class (`extrude`/`revolve`/2D-axis booleans → general analytic booleans → fillets/shells → trimmed NURBS).
- **CI Differential Oracle:** Every PR runs our parametric corpus through `parts-geom` → exports STEP AP214/AP242 → reimports into headless **OpenCASCADE (OCCT)** in CI and asserts identical solid count, volume (`±0.01%`), bounding box (`±0.01 mm`), bore diameters (`±0.005 mm`), and valid watertight topology.

---

## 2. `parts-lang` — The `.parts` Declarative CAD Language

Why own a dedicated DSL instead of embedding Python (`build123d` / `CadQuery`)?
1. **Eliminates the #1 LLM failure mode:** On Parametric CAD Bench V3, models drop to ~40% on create-and-edit largely due to broken Python API selectors, mutable state, and opaque OCCT tracebacks.
2. **Zero Python runtime:** Pure-Rust compilation in `<20 ms`, deterministic termination (no infinite loops, no shell/network escape), and surgical 1-number updates when the user clicks `Keep` on a slider.
3. **Requirements live in the diff:** Inline `must` assertions ensure an agent cannot silently weaken a strength or clearance requirement without showing up in `git diff`.

### 2.1 Language Design Goals
- **Compact enough to fit its entire grammar + idioms in `<2,000` tokens** inside `parts skill --install`, so any coding model (Astra, Opus, Neon, local models) writes valid `.parts` zero-shot on turn 1.
- **Teaching diagnostics:** Every parse/type/reference error prints the exact source span, expected units or available named faces, and a one-line fix suggestion.
- **Physical units are mandatory:** Bare numbers are dimensionless scalars only; lengths (`mm`, `cm`, `in`), angles (`deg`, `rad`), forces (`N`, `kgf`), stresses (`MPa`), and torques (`N*m`) are type-checked at compile time (`#UNIT!`).

### 2.2 Example `.parts` File (`bearing-block.parts`)

```text
parts 1

# Bounded parameters become interactive sliders in View tab
param bore_d   = 22.20 mm in 21.8..22.6 "Seat bore"
param pitch    = 50.0 mm  in 40..70     "Bolt spacing"
param wall     = 4.5 mm   in 3.0..8.0   "Minimum wall"
param height   = 34.0 mm  in 28..45     "Center height"

# Purchased hardware from Open Hardware Pack (offline-first, pinned in parts.lock)
buy bearing = "skf/608-2rs"
buy bolt    = "din912/m4x10-ss" qty 2
buy insert  = "ruthex/rx-m4x8.1" qty 2

part housing {
  material "PETG"
  made by print(walls: 4, infill: 40%, supports: false)

  base = rect(pitch + 18 mm, 24 mm)
    |> round(4 mm)
    |> extrude(8 mm)

  tower = circle(bore_d / 2 + wall)
    |> at(y: height - 8 mm)
    |> hull(rect(bore_d + 2 * wall, 8 mm))
    |> extrude(24 mm, centered: true)

  body = base + tower
    |> fillet(base.top & tower.sides, 2.5 mm)

  # Semantic cutouts automatically bind fit tolerances & orientation
  seat   = bore(bearing.od, depth: 24 mm, fit: slip(0.06..0.14 mm)) in body.front at(z: height)
  mounts = [left: -pitch / 2, right: +pitch / 2]
    |> bore(bolt.clearance, through: true) in base.top

  seam away from body.front
}

assembly block {
  place housing at origin
  mate bearing.outer to housing.seat.axis, flush: housing.front
  mate bolt[left]  to housing.mounts[left].axis,  seat: housing.base.top
  mate bolt[right] to housing.mounts[right].axis, seat: housing.base.top
}

# Inline physical proof gates (cannot be silently dropped by an agent)
must no_clash(block)
must fit(bearing.outer in housing.seat)
must wall_thickness(housing) >= 2.4 mm
must hold 80 N radial on housing.seat, safety_factor: 2.0
must printable(housing, overhang_max: 45 deg)
```

### 2.3 Secondary Front-Ends & Raw Import Mode
- **Partdown 2 importer (`parts-lang/src/partdown.rs`):** Compiles Partdown 2 `.part` files directly into the exact same `FeatureGraph` IR so Claude 3D Builds designs can be opened, diffed, verified, and sliced natively in `parts`.
- **Direct STEP / 3MF / STL Review Mode:** Running `parts external.step` skips `parts-lang` compilation and loads the solid straight into `parts-geom` → `parts-proof` → `parts-fab` → `parts-view`—giving instant review, diffs, DFM heatmaps, bore metrology, and slicing for exports from `build123d`, Fusion, SolidWorks, or Claude 3D Builds with zero setup.
