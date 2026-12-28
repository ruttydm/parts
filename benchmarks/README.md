# `parts` 50-Task Create-and-Edit CAD Benchmark

This benchmark evaluates `.parts 1` declarative CAD against imperative Python `build123d` across **50 structured mechanical CAD tasks** (**25 Create tasks `C01`–`C25`** + **25 Follow-Up Edit tasks `E01`–`E25`**), modeled after real maker and robotics engineering revisions where coding agents fail most often (topological index breakage, unit mistakes, and multi-line rewrites).

## Benchmark Corpus (12 Mechanical Archetypes)

| # | Category | Create / Edit Tasks | Example Geometry & Revision |
|---|---|---|---|
| 1 | **Brackets** | `C01`/`E01` – `C03`/`E03` | M4 L-bracket, gusseted wall bracket, 2020 extrusion gusset (pitch, wall, width edits) |
| 2 | **Bearing Housings** | `C04`/`E04` – `C06`/`E06` | 608-2RS pillow block, flanged 608 cartridge, dual-608 idler block (pitch, bore Ø, span edits) |
| 3 | **Flanged Spacers** | `C07`/`E07` – `C08`/`E08` | Stepped M4 wheel spacer, counterbored standoff collar (height, length edits) |
| 4 | **Motor Mounts** | `C09`/`E09` – `C10`/`E10` | NEMA 17 stepper faceplate, right-angle L-mount (thickness, wall edits) |
| 5 | **Enclosures** | `C11`/`E11` – `C13`/`E13` | ESP32 sensor enclosure, ventilated relay box, DIN-rail junction housing (length, depth, wall edits) |
| 6 | **Cable Clips** | `C14`/`E14` – `C15`/`E15` | Hinged PETG desk cable clip, dual-channel wall wire organizer (desk opening, channel Ø edits) |
| 7 | **Heat-Set Plates** | `C16`/`E16` – `C17`/`E17` | Ruthex M3 VESA adapter plate, Arca quick-release base (insert pitch, plate length edits) |
| 8 | **Sensor Mounts** | `C18`/`E18` – `C19`/`E19` | VL53L1X ToF lidar carrier, microswitch endstop mount (hole pitch, base wall edits) |
| 9 | **Bushings** | `C20`/`E20` – `C21`/`E21` | Flanged pivot sleeve bushing, shouldered cable-pass grommet (running-fit bore Ø, OD edits) |
| 10 | **Slotted Links** | `C22`/`E22` – `C23`/`E23` | Adjustable belt-tensioner link, parallel servo linkage bar (slot travel, pin pitch edits) |
| 11 | **Manifolds** | `C24`/`E24` | 3-port pneumatic distribution block (port pitch edit) |
| 12 | **Stepped Shafts** | `C25`/`E25` | Shouldered 608-bearing drive axle (shaft length edit) |

## Evaluation Protocol & Metrics

1. **Token Efficiency (`.parts` vs `build123d`):**
   - Each of the 25 Create tasks and 25 Follow-Up Edit tasks is paired with an equivalent, realistic `build123d` Python reference snippet.
   - Tokens are measured deterministically with the conservative BPE estimator `parts_cli::skill::estimate_token_count` (`max(ceil(words * 4 / 3), ceil(chars / 3.6))`).
   - Pass criterion: `.parts` uses strictly fewer tokens on Create, Edit, and total across all 50 tasks (`>= 15%` savings).
2. **Follow-Up Edit Survival & Surgical Rewrite:**
   - Every follow-up edit (`E01`–`E25`) is applied via `parts_lang::rewrite_param_in_source` and asserted to mutate **exactly 1 source line** with zero reformatting and zero integer face/edge indices (`.faces()[N]` / `.edges()[N]`).
   - Pass criterion: `25/25` (100%) surgical edit survival in `.parts`, strictly beating index-dependent imperative `build123d` scripts.
3. **Deterministic `#REF!` Topological Naming:**
   - Verified directly on `parts-geom` (`box_solid` + `split_face_by_plane` + `BRepSolid::resolve_face`): splitting a named face raises `#REF!` with both exact candidate paths rather than silently binding to the wrong integer face index.
4. **End-to-End Compile, Incremental DAG, Proof, and Spatial Diff Pipeline:**
   - Exercises `parts_lang::parse_parts` → `parts_lang::build_scene_incremental` (`DagCache`) → `parts_proof::evaluate` → `parts_lang::rewrite_param_in_source` → `parts_geom::compute_spatial_diff`, asserting watertight manifold topology and measurable volumetric/face diffs after every edit.

## Running the Benchmark

```bash
cargo test -p parts-cli --test benchmark_50 -- --nocapture
```
