# Bowerbird Hardware CI Templates for `parts`

This directory contains the canonical **Bowerbird Ruby v2.1** pipelines and workflows for running autonomous hardware engineering CI/CD on any Git repository of `.parts` files.

See [docs/09-hardware-ci-with-bowerbird.md](../docs/09-hardware-ci-with-bowerbird.md) for the full architecture and runner tiering specification.

## Included Templates

| Template | Bowerbird Name | Trigger | Purpose |
|---|---|---|---|
| `app/pipelines/hardware_pr.rb` | `ci/hardware-pr` | PR, push, manual | Runs `parts check --strict`, `parts try --test all --fea`, `parts slice --auto-orient --reinforce-fea`, and `parts diff --against origin/main` in parallel; renders quad spatial diff + DFM/FEA heatmaps; runs an independent visual judge; emits an immutable manufacturing bundle (`3mf,step,bom,pdf`, plus `dxf`/`urdf` when applicable). |
| `app/pipelines/printer_matrix.rb` | `ci/printer-matrix` | Tag, manual | Qualifies and slices the assembly across `bambu-p1s` (PETG), `bambu-a1m` (PLA), `prusa-mk4s` (ASA), and `voron-24` (ABS) in parallel. |
| `app/workflows/repair_part.rb` | `factory/repair-part` | Manual, webhook | Reads human 3D viewport pins (`parts notes --json`), runs a bounded CAD engineer agent (`Permissions::EditPartsOnly`) for up to 4 rounds against `HardwarePr`, resolves pins on pass, or escalates to a human engineer. |
| `app/workflows/pilot_print.rb` | `release/pilot-print` | Manual | Qualifies a commit, checks live workshop filament/hardware stock, opens a `run.review` approval gate with diff PNG and BOM cost, dispatches an idempotent `once_per:` print via `parts print`, and records caliper sign-off. |

## Quick Start in Your Hardware Repository

1. **Copy the templates** into the root of your `.parts` repository:

   ```bash
   cp -r .bowerbird /path/to/your-hardware-repo/.bowerbird
   ```

2. **Point `TARGET_FILE` at your entry assembly** (defaults to `assembly.parts`) and commit your printer calibration profiles (e.g., `parts.lock` / `calibrations/*.toml`) so CI runs against measured printer tolerances instead of guesses.

3. **Bind your Bowerbird environment symbols** in your workspace config:
   - `Env::PartsRunner` — container or host image with the `parts` binary on `PATH` (and Mesa Lavapipe on headless Linux for `parts render`).
   - `Env::AgentBox` + `Permissions::EditPartsOnly` — sandboxed coding-agent runner restricted to editing `*.parts` and `*.view.toml`.
   - `Env::HardwareLabBe01`, `Targets::BeWorkshop::PrinterP1S`, `Connections::BeWorkshopInventory` — workshop printer target and BOM stock connector for `release/pilot-print`.
   - `Rubrics::MechanicalDesignReview` + `Policies::BoundedHardwareAgent` / `Policies::PhysicalDispatch` — review rubric and execution policies.

4. **Run locally before pushing** (the exact same deterministic commands CI runs):

   ```bash
   parts check assembly.parts --strict --json
   parts try assembly.parts --test all --fea --json
   parts slice assembly.parts --auto-orient --reinforce-fea --json
   parts diff assembly.parts --against origin/main --json
   parts render assembly.parts --views quad --changes -o reports/diff.png
   ```

5. **Run via Bowerbird (`bwb`)**:

   ```bash
   bwb run ci/hardware-pr
   bwb run ci/printer-matrix
   bwb run factory/repair-part --input file=assembly.parts --input branch=feat/fix-fit
   bwb run release/pilot-print --input commit=$(git rev-parse HEAD)
   ```

## Exit Code Contract

Every `parts` command follows strict deterministic exit codes so Bowerbird distinguishes physical defects from syntax/environment issues:

- `0` — Pass / qualified (all proofs, tolerances, and bounds satisfied)
- `1` — Physical or proof failure (`#FIT!`, `#CLASH!`, `#CAL!`, `#WALL!`, `#RETAIN!`, FEA safety factor failure, or failed `must` gate)
- `2` — Usage, syntax, missing file, or runtime error
