# 05 — Direct B-Rep Slicer & Fabrication (`parts-fab` — `Build It`)

## 1. Why Build a Native Pure-Rust B-Rep Slicer

Traditional 3D printing throws away exact geometry at the worst possible moment:
`Exact B-Rep CAD → lossy faceted STL triangles → slicer guesses arcs back out → loses all face names, bore IDs, and FEA stress zones.`

Because `parts-geom`, `parts-proof`, `parts-sim`, and `parts-fab` live in **one vertically integrated Rust binary**, `parts-fab` slices **directly from exact B-rep solids**:

1. **Exact Analytic Arc Toolpaths (`G2` / `G3`):** Intersecting a horizontal Z layer plane with an analytic cylinder, cone, or torus produces exact circular/elliptical curves—emitting smooth native `G2`/`G3` arcs (or ultra-clean adaptive segments where firmware prefers) with zero STL faceting artifacts.
2. **Semantic Named-Face Slicing Controls:** Because every perimeter segment remembers its source `FaceId`:
   - `seam away from housing.front` deterministically places Z-seams on hidden interior/rear faces.
   - `iron housing.top` or `fuzzy housing.grip` targets exact named faces from the `.parts` file—never painting triangles manually in a GUI.
   - Per-bore calibrated compensation applies directly to exact cylindrical bore loops (`Vertical` vs `Horizontal` compensation) without distorting unrelated walls.
3. **FEA-Driven Reinforcement & Strength-Optimal Orientation:**
   - `parts-fab` reads the peak stress field from `parts-sim` to automatically propose orientations that avoid putting peak tensile load across Z layer lines, or locally boost perimeter count / infill around high-stress bosses and heat-set insert zones.

---

## 2. `parts-fab` Pipeline Architecture

```text
Exact B-Rep Assembly + build.toml + FEA stress field + Printer/Filament Profile
  │
  ├─ 1. Auto-Orientation & Multi-Plate Nesting
  │     Evaluates candidate orientations by (Z-strength score, support area, bed adhesion, height);
  │     packs multi-part / multi-material builds onto 1..N plates respecting physical bed exclusion zones.
  │
  ├─ 2. Exact B-Rep Layer Slicing (Parallel across Z via rayon)
  │     Intersects exact B-rep faces at adaptive Z heights -> closed exact 2D loops (outer + holes)
  │     carrying source FaceId + overhang angle + local stress tags.
  │
  ├─ 3. Toolpath Generation (Pure Rust)
  │     - Variable-width perimeters (Arachne-style thin-wall filling, exact bore offset)
  │     - Bridge detection & directional spanning
  │     - Infill generators (Gyroid, Cubic, Grid, Lightning, Stress-graded local density)
  │     - Tree & grid support generation (respecting support-interface Z gap)
  │     - Semantic seam placement, scarf-joint seam option, wipe/retract, pressure advance
  │     - Multi-material purge tower & filament swap waste accounting
  │
  ├─ 4. Deterministic Kinematics, Costing & G-Code Verification
  │     Computes exact travel/print time (trapezoidal/junction-deviation planner),
  │     exact filament grams (model + support + purge), energy kWh, and verifies
  │     bed bounds, exclusion zones, nozzle collisions, and volumetric flow limits.
  │
  └─ 5. Outputs & Direct Dispatch
        - Verified `.gcode` / `.3mf` (multi-plate Bambu/Prusa/Orca compatible)
        - Live 3D toolpath stream directly into `parts-view` (zero file round-trip!)
        - Direct printer dispatch: Bambu LAN (MQTT/FTPS), Klipper (Moonraker), OctoPrint, Prusa Connect
        - 2D fabrication: DXF flat patterns + 1:1 scaled printable PDF cut templates (laser/sheet/cardboard)
```

### Slicer Validation Strategy (Zero Silent Regressions)
- Every slicer commit is tested by a pure-Rust **G-code kinematic & bounds verifier** (checks zero extrusion out of bounds, zero travel through exclusion zones, continuity, flow rate <= filament `max_volumetric_speed_mm3_s`, layer adhesion coverage).
- For every real physical milestone (Bearing Block, Electronics Enclosure, Articulated Mechanism), prints sliced by `parts-fab` are physically printed and compared side-by-side against OrcaSlicer reference prints for dimensional accuracy, surface quality, seam cleanliness, and print time.
- Users can always export clean **multi-plate `.3mf` or `.step`** in 1 click if they ever want to open a build in OrcaSlicer, Bambu Studio, or PrusaSlicer.

---

## 3. Open Hardware Pack Spec & Optional DIYMapper / Abundance Bridge

Real physical objects are rarely a single blob of plastic—they combine custom parts with off-the-shelf hardware (Ruthex M3 inserts, SKF 608-2RS bearings, DIN 912 bolts, N52 magnets, 2020 extrusions, IKEA SKÅDIS footprints).

`parts` defines an **open, offline-first Hardware Pack specification** (`hardware-pack.v1`):

```toml
# hardware-packs/core-metric/ruthex-rx-m3x5.7.toml
schema = "parts.hardware/v1"
id = "ruthex/rx-m3x5.7"
name = "Ruthex M3 × 5.7 mm Brass Heat-Set Insert"
category = "heat-set-insert"
manufacturer = "Ruthex"
sku = "RX-M3x5.7"

[dimensions]
outer_diameter_mm = { nominal = 4.60, min = 4.55, max = 4.65 }
length_mm = { nominal = 5.70, min = 5.60, max = 5.80 }
thread = "M3x0.5"

[mating.fdm_bore]
recommended_bore_mm = { nominal = 4.00, min = 3.92, max = 4.08 }
min_depth_mm = 6.70
lead_in_chamfer_mm = 0.50
min_surrounding_wall_mm = 1.80
pullout_max_n = { pla = 420, petg = 380, abs = 350 }

[geometry]
solid_step = "assets/ruthex-rx-m3x5.7.step"
cutout_step = "assets/ruthex-rx-m3x5.7-cutout.step"
```

### Clean OSS vs. Commercial Separation
- **100% Offline Core:** `parts` ships a starter open metric hardware pack (M2–M5 DIN fasteners, heat-set inserts, N52 magnets, 608/623 bearings) and reads local packs from `~/.config/parts/packs/` or project folders with zero internet access.
- **Optional Provider Protocol (`parts.provider/v1`):** External registries or fulfillment services plug in via a clean, user-configured TOML endpoint:
  - **DIYMapper provider (optional):** Resolves live global landed prices, spectrophotometer filament hex/TD matching, personal Workshop Spool/Bin inventory, and calibrated SKU packs into `parts`.
  - **Abundance provider (optional):** Accepts an explicitly exported verified build bundle (`.3mf` + `bom.toml` + `parts.lock` + proof certificate) for 1-click DIY Kit / Prepped Kit / Assembled fulfillment quotes.
- Neither provider is bundled, required, or phoned home by default.

---

## 4. BOM Compiler & Illustrated Assembly Guides

`parts-fab` automatically compiles the **Build It** deliverables from the verified assembly graph:
- **Structured BOM (`bom.toml` / CSV / Markdown):** Groups printed parts (material, color hex, grams, plate #, print time) alongside purchased hardware (exact SKU, qty, mating features, tool required).
- **Animated Step-by-Step Assembly Guide:** Derived from the assembly dependency graph (`parts-proof` insertion order)—each step carries camera keyframes, moving-part slide animations in `parts-view`, highlighted fasteners, and exports cleanly to standalone Markdown + rendered PNGs or print-ready A4 PDF.
