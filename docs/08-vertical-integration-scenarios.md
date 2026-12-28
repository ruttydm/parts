# 08 — Real-World Scenarios, Advantages & Honest Implications of Full Vertical Integration

## Why Glued CAD Stacks Break (The "Lossy Boundary" Problem)

Every traditional and AI-CAD toolchain today is a relay race between 4 to 6 separate programs that do not share a data model:

```text
CAD Authoring (Fusion / build123d / Claude)
   ──[drops face names & tolerances into STL/STEP]──►
Mesh Repair / Viewer (Three.js / Trimesh)
   ──[drops print orientation & anisotropy]──►
FEA / Physics (CalculiX / MuJoCo)
   ──[drops stress fields & bore IDs]──►
Slicer (OrcaSlicer / Bambu Studio)
   ──[guesses arcs back out of triangles; wipes painted seams on re-export]──►
Printer (G-code)
```

At every arrow, critical engineering truth is thrown away and then heuristically re-guessed downstream. Owning all 7 layers in one pure-Rust workspace eliminates every lossy arrow.

---

## Five Real-World Scenarios

### 1. The Binding Bearing & Heat-Set Insert (Geometry ↔ Calibration ↔ Slicer)
- **Glued stack:** You design a `Ø22.0 mm` horizontal bore for a `608-2RS` bearing, export an STL (now 64 flat triangles whose chord error shrinks the effective hole), apply a global XY compensation in the slicer that also warps unrelated cosmetic slots, wait 3 hours, and the bearing cracks the boss. You tweak CAD to `22.25 mm`, re-export, re-slice, and reprint.
- **Vertical `parts`:** Source declares `mate bearing.outer to housing.seat.axis, fit: slip(0.06..0.14 mm)`. `parts-geom` keeps `housing.seat` as an exact horizontal analytic cylinder. `parts-proof` checks your dated `P1S · PETG · 0.4 mm` horizontal bore calibration (`-0.22 mm ± 0.06 mm`) and flags `#FIT!` if worst-case stackup binds. `parts-fab` slices that exact cylinder straight into smooth **`G2`/`G3` arcs** and offsets **only `housing.seat`** by `+0.22 mm`. **It fits on print #1.**

### 2. The Desk Clip That Passes FEA and Snaps in Real Life (FEA ↔ Slicer Orientation)
- **Glued stack:** Isotropic FEA reports a `3.2×` safety factor. You print the clip upright for clean overhangs. Two days later it snaps cleanly along a Z-layer seam under a fraction of the rated load because the FEA never knew the slicer's layer direction, and the slicer never knew where bending stress peaks.
- **Vertical `parts`:** `parts-sim` reads the exact build orientation, wall loop count, and infill from `parts-fab`, computes separate XY and **Z-interlayer delamination** safety factors, catches the upright failure (`0.6×`), and feeds peak-stress voxels back to `parts-fab`—which either rotates the part onto its side (`3.4×`) or raises perimeter walls from 3 → 6 + 100% infill **only around `clip.neck`**.

### 3. The 1-Minute "Spatial PR" Agent Iteration (DSL ↔ Face Lineage ↔ Viewport ↔ CLI)
- **Glued stack:** You ask an agent to thicken a wall and chamfer a lip. In Python/OCCT, upstream thickness changes shift `edges[14]` onto an internal bore; OCCT throws a cryptic exception or chamfers the wrong edge; the Electron/Three.js viewer blanks out; you spend 15 minutes debugging.
- **Vertical `parts`:** You click the lip in Rune and drop pin `#1` on `latch.lip: "chamfer 1.5 mm"`. Your agent runs `parts notes`, updates `clip.parts`, runs `parts check` (18 ms—ambiguous selectors raise `#REF!` with exact candidate names, never silently grab another edge), and inspects `parts render --changes -o diff.png`. You see green/red 3D volume diffs + *"Hook wall 3 → 4 mm, holds 78% more, bore `clamp.insert` drifted 0.00 mm"*. If the agent breaks syntax mid-turn, the last good solid stays up.

### 4. Permanent Named-Face Seams & Textures Across Parametric Variants (B-Rep ↔ Slicer)
- **Glued stack:** You paint a hidden Z-seam and fuzzy grip skin in OrcaSlicer. Then you widen the enclosure by 10 mm and re-export the STL—triangle IDs scramble, and every painted seam/modifier is wiped out.
- **Vertical `parts`:** You declare `seam away from case.front_bezel` and `fuzzy case.grip` once in `case.parts`. Because semantic `FaceId`s survive straight into `parts-fab`, seams and textures follow the right faces automatically across every future edit or slider variation forever.

### 5. Millisecond On-Demand Micro-Factory Compilation (Synergy With `Abundance` & `DIYMapper`)
- **Glued stack:** Running custom made-to-order hardware kits requires heavy Python/OCCT + headless OrcaSlicer + mesh-repair containers eating gigabytes of RAM, multi-second cold starts, and fragile subprocess plumbing.
- **Vertical `parts`:** One ~15 MB pure-Rust binary validates a customer's parametric variant, proves `#FIT!`/`#CLASH!`/`#WALL!` against the workshop's live calibrated printers and exact stocked hardware SKUs, computes true print grams/time/cost, generates verified arc G-code, dispatches directly over Bambu LAN / Klipper Moonraker, and emits the illustrated QR assembly guide—running cleanly even on a Raspberry Pi 5 or tiny Nomad job.

---

## Honest Trade-Offs & Operational Implications

| Dimension | What Gets Dramatically Better | What You Must Manage Deliberately |
|---|---|---|
| **Runtime maintenance & packaging** | **Near-zero.** One static Rust binary on Omarchy Linux, macOS, and Windows. Zero Python/C++ DLL hell, zero broken upstream CLI flags. | Initial build-out covers 7 domains—only stays low-maintenance if every subsystem has automated **CI differential oracles** (`OCCT`, `MARB`, `CalculiX`, G-code verifier, `rune-headless`) before complexity grows. |
| **Mathematical depth** | Exact control over topological naming, arc slicing, and print-aware FEA. | General NURBS intersections, multi-edge variable rolling-ball fillets, and organic tree supports are hard math. Sequence strictly by real physical objects (Phase 1–2 analytic quadrics + Bearing Block/Enclosure; Phase 3–4 full NURBS/variable fillets). |
| **Agent speed & accuracy** | `<20 ms` compile/check loops, teaching diagnostics, identical desktop/headless PNGs, zero token waste on sliders. | No frontier model is pre-trained on `.parts` yet—so keep grammar `<2,000` tokens in `parts skill --install`, make errors self-teaching, and prove it beats `build123d` on the Phase 1 50-task benchmark. |
| **Ecosystem adoption** | Dual `MIT OR Apache-2.0` + native raw `STEP`/`3MF`/`Partdown 2` support lets anyone adopt `parts` immediately as a fast native Linux/Omarchy reviewer and slicer. | Early slicer prints must be ruthlessly benchmarked against real OrcaSlicer output on real printers so makers trust `parts-fab` G-code on day one. |
| **Strategic compounding** | Every fix improves all 7 layers simultaneously (Apple Silicon / Omarchy effect) and directly strengthens `DIYMapper` & `Abundance`. | Requires discipline to keep `parts` 100% offline-first and vendor-neutral so open-source trust stays rock solid. |
