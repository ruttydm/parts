# AGENTS.md — `parts`

`parts` is a clean-room, open-source (`MIT OR Apache-2.0`), vertically integrated pure-Rust + Rune CAD compiler, physical proof engine, simulator, B-rep slicer, and review studio.

Read [docs/README.md](docs/README.md) before changing architecture or adding dependencies.

## Non-Negotiable Rules

1. **Clean-room licensing (`MIT OR Apache-2.0`).**
   - Never copy code from `tables` upstream (`taylorotwell/tables` has no open-source license). Only independently written code—or Rutger's own clean modules (`omarchy.rs`, `palette.rs`, `cli/render.rs`) if explicitly ported—may enter this repo.
   - Never link or vendor GPL or AGPL crates (e.g., `sculta`, `OpenSCAD`, `FreeCAD`, `Open Maker`, `Kiln`, `OrcaSlicer`) into the `parts` binary. External tools may be invoked **only in CI/dev test oracles** (`tests/oracles/`), never as runtime dependencies.
2. **100% pure-Rust vertical runtime.**
   - Zero Python, zero `uv`, zero Chromium/WebView, zero C++ CAD kernel FFI in the shipped `parts` binary.
   - Use Rust `edition = "2024"` and `#![forbid(unsafe_code)]` in all pure domain crates (`parts-geom`, `parts-lang`, `parts-proof`, `parts-sim`, `parts-fab`). Confine any unavoidable GPU/OS interop to isolated adapters in `parts-view` / `parts-cli`.
3. **Bring your own harness (BYO-agent).**
   - Never add an embedded LLM chat panel, API key store, model picker, or cloud account requirement.
   - Every desktop inspection/verification action must have a deterministic CLI equivalent with `--json` output and meaningful exit codes (`0` pass, `1` physical/check failure, `2` usage/parse error).
4. **Unknown never becomes pass.**
   - Missing units, missing printer calibration, ambiguous face references, or unsupported exact operations must emit explicit diagnostics (`#UNIT!`, `#REF!`, `#SOLID!`, `#FIT!`, `#CAL!`, `#CLASH!`, `#WALL!`, `#RETAIN!`, `#STALE!`, `#APPROX!`). Never silently coerce or downgrade an error into a plausible-looking pass.
5. **Oracle-first development.**
   - Every math, geometry, proof, simulation, slicer, or UI capability must land with automated deterministic tests (analytic invariants, OCCT STEP round-trip oracles, MARB assembly checks, G-code kinematic bounds, or `rune-headless` pixel/tree tests).
6. **Single shared renderer.**
   - Desktop viewport (`App::with_gpu` + `Compositor` + `El::effect`) and headless `parts render` PNG output must share one `wgpu` rendering core (`parts-view`) so humans and agents see identical pixels.
7. **Calm Omarchy desktop.**
   - Review-first UI: no sketch toolbars, no constraint ribbons, no WYSIWYG feature-tree editing. Follow Omarchy theme/font/corner settings live without manual hooks; preserve clean light/dark fallbacks on macOS and Windows.
8. **Offline-first & open hardware specs.**
   - All core features (compile, check, calibrate, simulate, slice, export, local hardware packs) must work 100% offline. Optional external providers (e.g., DIYMapper / Abundance) plug in behind open versioned specs, never hard-coded lock-in.

## Linear & Git

- Linear team: `GIN`, project: `parts` (`https://linear.app/ginger-media/project/parts-c18e480d4824`).
- Branch naming: `<type>/gin-<id>-short-slug` (never commit directly to `main` once a remote is attached and implementation starts).
- Every PR body carries `Linear: GIN-<id>`.
