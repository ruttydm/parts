# 06 — Desktop UI, Omarchy Theming & BYO-Harness CLI/MCP Contract

## 1. The Calm Omarchy Review Desk (`parts` Desktop App)

`parts` wears the same calm, focused discipline as `tables`—built from scratch in Rust + **Rune** (`anomalyco/rune`):

- **Zero clutter:** No chat box, no model selector, no API keys, no sketch/extrude toolbars.
- **Left sidebar:** Search filter, open `.parts` / `.step` / `.3mf` files, collapsible project folders (stored in `.parts.toml`), active part/hardware visibility list (`print` vs `buy` tags), review pins list, and compact physical-check summary. Bottom corner shows active printer/material calibration (`P1S · PETG · 0.4 mm · Measured Dec 28`).
- **Top bar:** Active filename + clean **4-tab switcher** (`View`, `Code`, `Try It`, `Build It`, keys `1`–`4`).
- **Bottom status bar:** Live file-watch state (`Follows the file · Rebuilt in 18 ms`), active CLI command echo, pass/warning/error counts, and total solid mass (g).
- **Last-good fallback:** If an agent writes broken syntax mid-turn, the 3D viewport keeps the last valid solid rendered with a compact error strip showing the exact line and `#DIAG!` code.
- **Omarchy live theming (clean-room implementation):** Polls `.local/state/omarchy/current/theme/colors.toml` (falling back to `.config/omarchy/current/theme/colors.toml`), `fc-match monospace`, and `hyprctl -j getoption decoration:rounding` so switching desktop themes (Gruvbox, Catppuccin, Rosé Pine, Tokyo Night, Everforest, etc.) recolours the open window—and the 3D viewport background/grid/highlight accents—immediately. Clean light/dark fallback on macOS, Windows, and non-Omarchy Linux.

---

## 2. The 4 Tabs & Exact Feature Map

### Tab 1: `View` (`1`) — Inspect, Diff, Slide & Pin
- **Viewport toolbar:** `Explode` (`Space`), `Section` (`X`), `Changes` (3D spatial diff vs `HEAD`), `Overhangs / DFM`, camera presets (`Iso`, `Front`, `Right`, `Top`, `Fit`).
- **Native `wgpu` rendering:** Smooth PBR shading + crisp silhouette & sharp-feature analytic edge outlines + subtle ground grid + interactive XYZ triad.
- **3D Spatial PR Diff:** Toggle `Changes` to highlight added volume (**green**), removed volume (**red**), and shifted bores (**amber**), paired with a plain-English delta card (*"Hook wall 3 → 4 mm, holds 78% more — click to focus"*).
- **Named-Face Review Pins (`P`):** Click any face/edge → drop a numbered pin bound to its semantic ID (`latch.lip`, `housing.seat`). Pin popover shows the note, **`Copy`** (copies exact face reference + note for pasting into any agent), and **`Mark fixed`**. Pins persist in `model.view.toml` and survive rebuilds.
- **Live Sliders (`rune-knobs`) + `Keep`:** Bounded `param` declarations render as tactile sliders beneath the viewport. Dragging recomputes in `<20 ms` in memory without modifying source; clicking **`Keep`** surgically rewrites that single number in `.parts`.
- **Metrology Caliper (`M`):** Click any two faces, edges, or bore centers to inspect exact analytic distance, bore diameter, local wall thickness, and calibrated printed-size prediction.

### Tab 2: `Code` (`2`) — Read-Only Source, Diffs & Proofs
- Syntax-highlighted read-only `.parts` viewer + inline Git diff hunks (`-` / `+`) + single `Open in $EDITOR` button.
- **Bidirectional Code ↔ 3D Highlight:** Hovering a feature line or `must` assertion illuminates the exact faces it owns in the 3D viewport; clicking a face in `View` jumps directly to its defining line.
- Displays every `must` proof inline with live pass/fail badge and numeric margin.

### Tab 3: `Try It` (`3`) — Physical Proof, Motion & Stress
- **Interactive Mechanism Controls:** Drag sliders/handles for revolute hinges, prismatic slides, gear ratios, or click `Pull` / `Push` / `Tip test` to run scripted kinematic/XPBD scenes live in the viewport.
- **Calibrated Fit & Clash Panel:** Lists every `buy` hardware bore with drawn Ø, predicted printed Ø, calibrated tolerance interval, and pass/`#FIT!`/`#CAL!` status, plus pairwise clash volumes.
- **DFM & Anisotropic FEA Overlays:** Toggle per-face overhang/wall/bridge heatmap or orthotropic von Mises / **Z-layer delamination** stress heatmap with explicit MPa scale, safety factor, deflection, and provenance label (`estimated`).

### Tab 4: `Build It` (`4`) — Slicer, Plates, BOM & Dispatch
- **Multi-Plate Bed Viewer:** Shows exact arranged plates, bed exclusion zones, and a live **Z-layer + G-code toolpath scrubber** (color-coded by perimeter, infill, bridge, overhang, support, seam, travel—rendered directly by `parts-view`).
- **Exact Print Costing:** Filament grams (model + support + purge), estimated print time, filament cost, and warnings if any plate violates bed/flow limits.
- **Structured BOM & Animated Steps:** Printable parts + exact-SKU purchased hardware + clickable assembly steps that animate parts into place.
- **Action Bar:** `Export 3MF`, `Export STEP`, `Export G-Code`, `Export DXF/PDF`, `Send to Printer`, and optional configured provider actions (`Open in DIYMapper` / `Quote Kit`).

---

## 3. Complete BYO-Harness CLI Surface

Every command works headlessly with no window open, supports `--json` for machine parsing, and uses strict exit codes (`0` = pass, `1` = physical/proof failure, `2` = syntax/usage error).

| Command | What It Does |
|---|---|
| `parts [file]` | Open the Rune desktop studio (or focus existing window on `file`) |
| `parts check <file> [--strict] [--json]` | Compile + run all `parts-proof` checks (`#UNIT!`..`#APPROX!`) & `must` gates; exits `1` on failure |
| `parts diff <file> [--rev HEAD]` | Print parameter, mass, bore, clash, and safety-factor deltas since a Git rev or snapshot |
| `parts render <file> [--views quad\|iso\|front\|section] [--changes] [--dfm] [--stress] [--dims] -o out.png` | Headless `wgpu` PNG render via the exact desktop renderer (with optional green/red 3D diff & callouts) |
| `parts inspect <file> [face_or_part]` | Dump exact analytic geometry, bounding box, mass, bore table, wall thickness, and available semantic face names |
| `parts notes <file> [--resolve 1,2]` | List or resolve human 3D viewport review pins with exact semantic face IDs, XYZ, normals, and source spans |
| `parts set <file> param=value [--dry-run]` | Surgically update one bounded parameter in source and print every cascading metric/check delta |
| `parts calibrate [--printer P --material M]` | Generate/slice a 5-min calibration coupon (`parts calibrate record` saves caliper measurements) |
| `parts try <file> [--test all\|name]` | Run kinematic sweeps, tipping, XPBD motion assertions, and print-aware FEA headlessly |
| `parts slice <file> [--plate all\|1] [-o out.gcode]` | Run native B-rep slicer; print exact grams, time, supports, flow/bounds checks, and write G-code/3MF |
| `parts print <file> --printer <name>` | Slice, verify bounds, and dispatch straight to Bambu LAN / Klipper / OctoPrint / Prusa Connect |
| `parts build <file> [--format 3mf\|step\|stl\|dxf\|pdf\|bom]` | Export verified fabrication bundle, BOM, and illustrated assembly guide |
| `parts folder add <name> <files...>` | Group project files into sidebar folders inside `.parts.toml` |
| `parts skill --install` | Install the `<2,000`-token `parts` CLI + `.parts` DSL skill into Claude Code, Codex, OpenCode, Cursor, etc. |
| `parts mcp` | Run an optional stdio / Streamable HTTP MCP server (5 compact verbs: `check`, `inspect`, `notes`, `render`, `build`) for terminal-less hosts, updating the open window live |

### Canonical Agent Loop (Zero Custom Harness Needed)

```bash
# 1. Agent edits bearing-block.parts in place
# 2. Agent reads human 3D viewport pins
parts notes bearing-block.parts --json

# 3. Agent verifies physical invariants (exits 1 on any #FIT! / #CLASH! / #WALL! / must failure)
parts check bearing-block.parts --strict

# 4. Agent inspects its own 3D visual diff (exact same pixels as the desktop app)
parts render bearing-block.parts --views quad --changes --dims -o /tmp/diff.png

# 5. Agent resolves addressed pins & verifies slice/export
parts notes bearing-block.parts --resolve 1
parts slice bearing-block.parts --json
```
