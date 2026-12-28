# 02 — Master Architecture & 7-Crate Workspace

## 1. The 7-Layer Vertical Stack

Every layer is owned as a pure-Rust crate behind explicit versioned interfaces. Nothing shells out to Python, Node, or external C++ libraries at runtime.

```text
┌─────────────────────────────────────────────────────────────────────────┐
│  Layer 7 · Studio UI & BYO-Harness Surface           crates/parts-cli   │
│  Rune 4-tab desktop (View/Code/Try/Build) · Omarchy live theme ·        │
│  CLI verbs · --json · skill --install · optional stdio/HTTP MCP         │
├─────────────────────────────────────────────────────────────────────────┤
│  Layer 6 · Shared GPU & Headless Renderer            crates/parts-view  │
│  wgpu PBR + analytic edges + depth picking + 3D spatial diff +          │
│  DFM/FEA heatmaps + G-code toolpath preview (Desktop == Headless PNG)   │
├─────────────────────────────────────────────────────────────────────────┤
│  Layer 5 · Direct B-Rep Slicer & Fabrication         crates/parts-fab   │
│  Exact B-rep plane slicing (G2/G3 arcs) · named-face seams ·            │
│  infill/supports · multi-plate · printer dispatch · BOM · 3MF · PDF     │
├─────────────────────────────────────────────────────────────────────────┤
│  Layer 4 · Physics & Print-Aware FEA                 crates/parts-sim   │
│  XPBD / Featherstone articulated motion · snap-fit/tipping checks ·     │
│  anisotropic FDM layer-aligned / H8-H20 / tet linear-elastic FEA        │
├─────────────────────────────────────────────────────────────────────────┤
│  Layer 3 · Deterministic Physical Proof Engine       crates/parts-proof │
│  10 hard diagnostics (#UNIT! #FIT! #CAL! #CLASH! #WALL! #RETAIN! ...) · │
│  BVH clash & sweeps · bore orientation calibration · CNC/sheet DFM      │
├─────────────────────────────────────────────────────────────────────────┤
│  Layer 2 · Typed Declarative DSL & Feature DAG       crates/parts-lang  │
│  .parts parser/typechecker · physical units · inline must proofs ·      │
│  content-hashed incremental DAG · Partdown 2 & STEP/3MF importers       │
├─────────────────────────────────────────────────────────────────────────┤
│  Layer 1 · Exact Pure-Rust B-Rep Geometry Kernel     crates/parts-geom  │
│  Analytic quadrics + trimmed NURBS · persistent topological naming ·    │
│  booleans · fillets · shelling · STEP AP214/242 · 3MF · STL · DXF · URDF│
└─────────────────────────────────────────────────────────────────────────┘
```

---

## 2. Cargo Workspace Layout

```text
parts/
├── Cargo.toml                   # Workspace root (edition = "2024", lints)
├── rust-toolchain.toml          # Stable Rust + clippy + rustfmt
├── AGENTS.md / CLAUDE.md
├── docs/                        # Master plan, subsystem specs, mockups
├── crates/
│   ├── parts-geom/              # Layer 1: Exact B-rep + NURBS + face lineage + STEP/3MF/DXF/URDF
│   ├── parts-lang/              # Layer 2: .parts DSL, unit checker, incremental DAG, importers
│   ├── parts-proof/             # Layer 3: 10 diagnostics, calibration coupons, BVH clash/sweeps, DFM
│   ├── parts-sim/               # Layer 4: XPBD/Featherstone motion + anisotropic print-aware FEA
│   ├── parts-fab/               # Layer 5: B-rep slicer (G2/G3), plates, printer LAN/API, BOM, guides
│   ├── parts-view/              # Layer 6: Shared wgpu 3D renderer (Rune Compositor + Offscreen PNG)
│   └── parts-cli/               # Layer 7: Binary `parts` (Rune desktop app, Omarchy, CLI, skill, MCP)
├── hardware-packs/              # Open Hardware Pack schema + starter metric seed (inserts, bolts, bearings)
├── benchmarks/
│   ├── create-edit/             # 50+ agent create-and-edit benchmark tasks (vs build123d)
│   └── corpus/                  # Parametric parts & assemblies regression corpus
└── tests/
    └── oracles/                 # Dev/CI-only differential tests (OCCT STEP, MARB, CalculiX, G-code, UI)
```

### Strict Dependency Direction (Acyclic DAG)

- `parts-geom` → zero internal crate dependencies (pure math + geometry + file codecs).
- `parts-lang` → `parts-geom`.
- `parts-proof` → `parts-geom`, `parts-lang`.
- `parts-sim` → `parts-geom`, `parts-proof`.
- `parts-fab` → `parts-geom`, `parts-proof`, `parts-sim` (reads FEA stress field for optional reinforcement/auto-orientation).
- `parts-view` → `parts-geom`, `parts-proof`, `parts-sim`, `parts-fab` (renders solids, diffs, heatmaps, FEA meshes, and G-code toolpaths).
- `parts-cli` → all library crates + `rune` + `rune-kit` + `toml_edit`.

All pure domain crates (`parts-geom`, `parts-lang`, `parts-proof`, `parts-sim`, `parts-fab`) declare `#![forbid(unsafe_code)]`.

---

## 3. Content-Hashed Incremental Feature Graph

To deliver `<20 ms` slider updates and instant spatial diffs without recomputing an entire assembly:

1. `parts-lang` compiles a `.parts` file (plus active ephemeral slider overrides) into an **immutable, content-hashed DAG** (`FeatureGraph`).
2. Each node hash combines `(operation_kind, normalized_unit_inputs, upstream_node_hashes, geometry_kernel_semver)`.
3. Compiled artifacts live in `.parts/cache/<blake3-hash>/`:
   - Serialized exact B-rep solid + persistent face/edge lineage table
   - Adaptive watertight tessellation (with recorded chord-error bound) + picking ID buffer
   - Triangle/face BVH for instant ray picking, section cuts, and clash queries
   - Cached proof reports (`parts-proof`), motion traces (`parts-sim`), and layer contours (`parts-fab`)
4. **Spatial Diff Engine:** Comparing `HEAD` (or any previous Git blob / saved snapshot) against the working tree evaluates both graphs into the same coordinate frame and computes:
   - Structural delta (changed parameters, added/removed/renamed features, modified `must` assertions)
   - Geometric boolean diff (`added = new \ old`, `removed = old \ new`) + per-bore center/diameter drift + mass/safety-factor delta.

---

## 4. Verified Rune GPU Integration Seam

Verified directly against Rune's pinned Rust source (`anomalyco/rune` rev `22b484a`, `crates/rune-host/src/app/options.rs:186` and `examples/gpu-compute/src/main.rs`):

- **Shared GPU device (zero CPU readback):** `parts-view` initializes a `wgpu::Device`/`Queue` (Vulkan on Linux/Omarchy, Metal on macOS, DX12 on Windows) and shares it into Rune via **`Gpu::try_from_wgpu`** and **`App::with_gpu`**.
- **Zero-copy viewport compositing:** `parts-view` implements Rune's **`Compositor`** trait, rendering the depth-buffered 3D scene (MSAA PBR solids + crisp analytic edge outlines + section caps + heatmaps + G-code lines + offscreen `R32Uint` face-ID picking texture) into a GPU texture painted directly at a Rune **`El::effect(VIEWPORT_SLOT)`** layout box.
- **Identical headless rendering:** `parts render` constructs the exact same `parts-view` `Compositor` + Rune overlay UI (`rune::render::Offscreen`) to emit annotated PNGs with zero window server required—working identically over SSH, inside coding-agent containers, and in CI (`rune-headless` regression tests).
- **Non-blocking UI thread:** Compilation, verification, simulation, and slicing run on a dedicated Rust worker pool (`rayon` / channel). The Rune UI thread stays locked at 60/120 Hz and retains the **last good solid** whenever an edit fails to parse or build.

---

## 5. On-Disk File & Sidecar Contract

Projects are ordinary Git repositories with zero proprietary databases:

```text
my-project/
├── .parts.toml              # Project settings: sidebar folders, default printer/filament, calibration refs
├── parts.lock               # Pinned Hardware Pack SKU versions + calibration coupon hashes
├── bearing-block.parts      # Authoritative parametric CAD source + inline `must` proofs
├── bearing-block.view.toml  # Sidecar: camera bookmarks, exploded state, visibility, named-face review pins
├── bearing-block.build.toml # Sidecar: printer profile, filament, bed placement, print/CNC overrides
└── .parts/                  # Gitignored regenerable cache (feature DAG blobs, meshes, BVHs, G-code)
```

### Rules of the File Contract
- **No silent mutations to source:** Viewing, orbiting, hiding parts, or dragging preview sliders never touches `bearing-block.parts`. Only explicit `Keep` (slider commit) or an external coding agent edits `.parts`.
- **Style-preserving TOML edits:** Sidecars use `toml_edit` so hand-written comments and key ordering survive round-trips with tiny `git diff`s.
- **Zero-setup file mode:** Running `parts some-export.step` or `parts model.3mf` works immediately on bare files with no `.parts.toml` required—opening the full viewer, section cut, caliper, DFM check, and slicer pipeline.
