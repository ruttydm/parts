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

### 2.2 Comparison Against Claude 3D Builds (`partdown 3`)

| Dimension | Claude 3D Builds (`partdown 3`) | `parts` (`.parts` v1) |
|---|---|---|
| **Project layout** | Smeared across 6+ files (`*.part.txt`, `main.asm.txt`, `try_it.tab.txt` JSON, `build_it.tab.txt` JSON, `*.test.txt`, `printer.txt`). | **One authoritative `.parts` file** for geometry, SKUs, mates, `must` proofs, slicer intent, and build steps. Only ephemeral UI state lives in `.view.toml`. |
| **Openness & learnability** | Proprietary, undocumented; relies on Anthropic post-training. | Open spec fitting in **`<2,000` tokens** inside `parts skill --install` so any coding harness writes it cleanly on turn 1. |
| **Bought hardware & BOM** | Untyped text strings in `build_it.tab.txt`; geometry guesses bore dimensions manually. | **First-class typed `buy` SKUs** (`buy insert = "ruthex/rx-m3x5.7"`) carrying exact CAD solid, cutout geometry, min wall, and worst-case tolerance intervals. |
| **Tolerances & calibration** | Hardcoded generic `"Bambu H2D"` assumption; nominal holes bind on real printers. | **Drawn ≠ Printed (`#FIT!`)** checked against dated printer × nozzle × material × `Vertical`/`Horizontal`/`Angled` calibration coupons (`#CAL!` if missing). |
| **Face identity** | Basic feature frames; no end-to-end face-to-slicer or review-pin link. | **Unbroken semantic face paths** (`clamp.neck`, `latch.lip`, `clamp.insert_bore`) shared across modeling, `must` proofs, direct B-rep slicing, and 3D review pins. |
| **Physics & FEA specs** | Separate JSON/test files prone to drifting from geometry. | **Inline `must` proofs** in `.parts` so an agent cannot silently drop or weaken a requirement without showing up in `git diff`. |
| **Slicer directives** | Process-level hints (`made by print(walls: 4, infill: 60, supports: false)`). | Keeps process hints **plus named-face B-rep slicing directives** (`bed on`, `seam away from`, `reinforce around`, `iron`, `fuzzy`) and native `G2`/`G3` bore arcs. |
| **Execution safety** | Runs in Anthropic cloud sandbox. | **Strictly declarative + bounded patterns/comprehensions** (zero arbitrary loops, zero shell/network access); always terminates in milliseconds locally. |

### 2.3 Complete Reference `.parts` File (`cable-clip.parts`)

```text
parts 1

# 1. Bounded parameters -> live sliders in View tab (`Keep` edits one exact token)
param desk  = 25 mm in 24..30 "Desk thickness"
param cable = 7 mm  in 4..10  "Cable diameter"
param wall  = 4 mm  in 2.5..6 "Hook wall"
param width = 18 mm in 14..28 "Clip width"

# 2. Typed off-the-shelf hardware (exact solid + cutout + tolerance interval)
buy insert = "ruthex/rx-m3x5.7"
buy screw  = "din912/m3x10-ss"
buy pin    = "din6325/d3x16-steel"

# 3. Parts with exact 2D/3D ops, named faces, and face-level slicer intent
part clamp {
  material "PETG"
  color    "#7a7265"
  made by print(walls: 4, infill: 40%, supports: false)

  profile = c_jaw(opening: desk, depth: 28 mm, wall: wall)
    + deck(w: 36 mm, h: 9 mm)
    - cable_saddle(d: cable, count: 2, pitch: cable + 4 mm)
    |> round(1.2 mm)

  solid = extrude(profile, width)
    |> chamfer(solid.outer_edges, 0.6 mm)

  # Semantic cutouts bind calibrated #FIT! + min-wall checks automatically
  hinge_bore  = bore(pin.od, fit: press(-0.04..+0.02 mm)) in solid.left_ear
  insert_bore = seat insert in solid.deck_top at(x: 30 mm, y: width / 2)

  # Direct B-rep slicer directives bound to persistent face names
  bed  on solid.side_left
  seam away from solid.front
  reinforce around solid.neck, walls: 6
}

part latch {
  material "PETG"
  color    "#5fa39c"
  made by print(walls: 4, infill: 40%, supports: false)

  solid = bar(len: 38 mm, h: 6 mm, w: width)
    |> round_corners(1.5 mm)
    |> add_lip(end: +x, h: 2.5 mm) as lip

  pivot_bore = bore(pin.od, fit: slip(0.10..0.22 mm)) in solid.left_end
  screw_bore = bore(screw.clearance, counterbore: screw.head) in solid.right_end

  bed  on solid.top
  seam away from solid.top
}

# 4. Assembly mates + articulation joints
assembly cable_clip {
  place clamp at origin
  mate  pin         to clamp.hinge_bore.axis, centered: true
  mate  insert      to clamp.insert_bore
  joint latch_hinge = revolute(latch.pivot_bore.axis to pin.axis, range: 0..115 deg)
  mate  screw       to latch.screw_bore.axis -> insert.thread
}

# 5. Inline physical proofs & Try It tests (live in git diff; `parts check` exits 1 on fail)
must no_clash(cable_clip)
must fit(pin in clamp.hinge_bore)
must fit(pin in latch.pivot_bore)
must fit(insert in clamp.insert_bore)
must wall_around(clamp.insert_bore) >= 1.8 mm
must swing_clear(latch_hinge, 0..115 deg)
must hold 20 N downward on latch.lip, safety_factor: 2.0
must hold 25 N pull on clamp.neck, safety_factor: 2.0, creep: 1000 h
must printable(clamp, overhang_max: 45 deg)
must printable(latch, overhang_max: 45 deg)

# 6. Build steps (drive animated Build It guide + BOM)
build cable_clip {
  step "Press heat-set insert"  install insert into clamp.insert_bore  tool: "soldering iron"
  step "Seat hinge pin"         install pin    into clamp.hinge_bore   via: latch.pivot_bore
  step "Lock cable latch"       fasten  screw  into insert.thread      tool: "2.5 mm hex key"
}
```

### 2.4 Core Grammar Principles for Coding Agents
1. **Pipes (`|>`) + named features (`as lip`, `insert_bore = ...`):** Linear, immutable pipelines with zero integer edge indices; ambiguous selectors raise `#REF!` with exact candidate names.
2. **Zero magic numbers for hardware:** `seat insert in solid.deck_top` pulls bore diameter, depth, lead-in chamfer, and min wall directly from the pinned Open Hardware Pack SKU.
3. **Requirements live beside geometry (`must ...`):** Any attempt by an agent to lower a load or loosen a clearance shows immediately in `git diff`.
4. **Shared nouns across FEA and slicing:** `bed on solid.side_left` simultaneously defines the Z-delamination axis for `parts-sim` and the build-plate orientation for `parts-fab`.
5. **Surgical slider edits:** Top-level `param name = value in min..max "Label"` declarations allow `Keep` to rewrite a single literal span without reformatting.

### 2.5 Existing CAD Files, Secondary Front-Ends & Reverse Engineering

`parts` requires zero upfront rewrite to deliver daily value on existing CAD libraries (McMaster, GrabCAD, Printables, MakerWorld, Fusion, SolidWorks, Onshape, FreeCAD, `build123d`, Claude 3D Builds):

1. **Mode 1 — Drop-In Native Viewer, Proof Checker & B-Rep Slicer (Zero Conversion):**
   - `parts bracket.step` / `parts housing.3mf` / `parts holder.stl` opens immediately with no `.parts.toml` required.
   - Full `View` inspection (orbit, section cut, explode, bore/wall caliper, **3D spatial diff between any two STEP/3MF files** via `parts diff v1.step v2.step`, review pins), `parts check` (analytic bore extraction on STEP or BVH cylinder fitting on STL/3MF), and **direct B-rep-to-`G2`/`G3`-arc slicing** on any imported `.step` file.
2. **Mode 2 — `import()` Inside `.parts` (Hybrid Assemblies & Remixes):**
   - `use board = import("vendor/rpi5.step")` (exact B-rep), `use grip = import("scans/handle.3mf")` (explicitly typed mesh; flags `#APPROX!` if exact B-rep precision is demanded), and `use flange = import_2d("laser/mount.dxf")` (exact 2D profile).
   - Boolean modifications (new holes, mounting ears, IKEA SKÅDIS hooks, shells) on imported STEP parts remain exact B-rep.
3. **Mode 3 — Agent-Assisted Reverse Engineering (`STEP`/Scan → Parametric `.parts`):**
   - `parts inspect legacy.step --json` extracts every planar face, cylindrical bore (axis, Ø, depth), fillet radius, symmetry plane, bbox, and volume.
   - A coding agent reconstructs a clean parametric `legacy.parts` and mathematically proves equivalence with `parts diff legacy.parts --against legacy.step` (volumetric IoU + bore drift `< 0.01 mm` + green/red 3D diff PNG).
   - **Direct code front-end:** Native **Partdown 2 (`.part`)** importer compiles straight into `parts-lang`'s `FeatureGraph`.
4. **Mode 4 — Proprietary Binary CAD (`.sldprt`, `.f3d`, `.fcstd`):**
   - Closed binary formats (SolidWorks `.sldprt`, Fusion `.f3d`) integrate cleanly through **STEP AP214/AP242** export rather than fragile binary reverse engineering. FreeCAD `.fcstd` (ZIP of BREP/STEP + XML) can be added later as an optional clean-room reader.
