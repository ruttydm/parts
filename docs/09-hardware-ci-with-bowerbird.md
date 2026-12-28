# 09 — Hardware CI/CD With Bowerbird & Self-CI Oracle Blueprint

This document records two complementary CI architectures:
1. **Hardware Engineering CI/CD (`parts` + Bowerbird Ruby v2.1)** — how engineering teams and makers run automated physical qualification, bounded agent repair loops, multi-printer matrices, and idempotent workshop dispatch on repositories of `.parts` files.
2. **`parts` Self-CI Oracles** — the concrete deterministic test harnesses (`OCCT`, `MARB`, `CalculiX`, G-code kinematics, `rune-headless`, agent benchmarks) that keep the 100% vertically integrated pure-Rust stack zero-maintenance for coding agents.

---

## Part 1: Hardware Engineering CI/CD (`parts` + Bowerbird)

Combining `parts` (a ~15 MB deterministic pure-Rust binary with `--json`, strict exit codes, and identical headless PNGs) with **Bowerbird** (`bwb` + `bowerbird-ruby-engine` hardened mruby guest, Kernel v2.1 syntax per `openfactory` ADR 0003) turns a Git repository of `.parts` designs into an **autonomous physical software factory**:

- **Git PRs become signed Engineering Change Orders (ECOs):** Every commit gets an immutable proof bundle (`proof.json`, `try-it.json`, `diff.png`, `heatmaps.png`, `3mf`, `step`, `bom.toml`, `assembly-guide.pdf`) bound to exact commit + `parts.lock` calibration hashes.
- **Idempotency protects physical atoms:** Bowerbird's `once_per:` keys, `Targets::` release separation, and `run.review` approval gates guarantee that a crash or durable replay never double-prints a 6-hour part or double-orders hardware.
- **Bounded agent repair loops:** `run.loop` feeds exact `#FIT!`/`#CLASH!`/Z-delamination diagnostics and human 3D viewport pins (`parts notes`) to a coding agent with a strict retry budget and clean human escalation.

### Example 1 — Hardware PR Qualification (`ci/hardware-pr`)

```ruby
# .bowerbird/app/pipelines/hardware_pr.rb
# Qualifies a hardware PR: physical proof checks, FEA/motion, B-rep slicing,
# spatial diff renders, and an independent visual judge.
class HardwarePr < Bowerbird::Pipeline
  name "ci/hardware-pr"
  on :pull_request, :push, :manual
  outcomes :qualified, :needs_human_review
  limits max_parallel: 8, max_duration: 30.minutes
  defaults in: Env::PartsRunner, timeout: 10.minutes
  concurrency :hardware_pr, per: :ref, cancel_in_progress: true

  def steps(run)
    src = run.checkout

    # 1. Deterministic physical proof, simulation & B-rep slicing in parallel
    checks = run.parallel :verify do |p|
      p.command :proof,
        argv: ["parts", "check", "assembly.parts", "--strict", "--json"],
        source: src,
        outputs: { report: "reports/proof.json" }

      p.command :try_it,
        argv: ["parts", "try", "assembly.parts", "--test", "all", "--json"],
        source: src,
        outputs: { sim: "reports/try-it.json" }

      p.command :slice_check,
        argv: ["parts", "slice", "assembly.parts", "--plate", "all", "--json"],
        source: src,
        outputs: { slice: "reports/slice.json" }

      p.command :diff_metrics,
        argv: ["parts", "diff", "assembly.parts", "--rev", "origin/main", "--json"],
        source: src,
        outputs: { diff: "reports/diff.json" }
    end

    # 2. Headless Rune wgpu renders (identical pixels to the desktop app)
    renders = run.parallel :renders do |p|
      p.command :spatial_diff,
        argv: ["parts", "render", "assembly.parts", "--views", "quad", "--changes", "--dims", "-o", "reports/diff.png"],
        source: src,
        outputs: { png: "reports/diff.png" }

      p.command :heatmaps,
        argv: ["parts", "render", "assembly.parts", "--dfm", "--stress", "-o", "reports/heatmaps.png"],
        source: src,
        outputs: { png: "reports/heatmaps.png" }
    end

    # 3. Independent-model visual judgment (catches ergonomic/seam issues pure math misses)
    verdict = run.judge :visual_sanity,
      rubric: Rubrics::MechanicalDesignReview,
      inputs: {
        diff_image: renders.spatial_diff.outputs.png,
        heatmap_image: renders.heatmaps.outputs.png,
        diff_metrics: checks.diff_metrics.outputs.diff,
        proof_report: checks.proof.outputs.report
      }

    # 4. Build immutable, commit-bound manufacturing bundle
    bundle = run.command :build_bundle,
      argv: ["parts", "build", "assembly.parts", "--format", "3mf,step,bom,pdf", "-o", "dist/"],
      source: src,
      outputs: {
        threemf: "dist/assembly.3mf",
        step: "dist/assembly.step",
        bom: "dist/bom.toml",
        guide: "dist/assembly-guide.pdf"
      }

    case verdict.value.decision
    when :pass
      run.finish :qualified,
        evidence: checks.evidence,
        diff_png: renders.spatial_diff.outputs.png,
        artifacts: bundle.outputs
    when :flag
      run.finish :needs_human_review,
        notes: verdict.value.findings,
        diff_png: renders.spatial_diff.outputs.png,
        artifacts: bundle.outputs
    end
  end
end
```

### Example 2 — Bounded Autonomous CAD Repair Loop (`factory/repair-part`)

```ruby
# .bowerbird/app/workflows/repair_part.rb
# Reads human 3D viewport pins (`parts notes`) + failing checks and iterates
# a coding agent up to 4 rounds until physical proofs pass.
class RepairPart < Bowerbird::Workflow
  name "factory/repair-part"
  on :manual, :webhook
  input Schemas::PartRepairInput
  outcomes :repaired, :needs_engineer
  policy Policies::BoundedHardwareAgent
  limits max_duration: 45.minutes

  def steps(run, input)
    src = run.checkout ref: input.branch

    pins = run.command :read_pins,
      argv: ["parts", "notes", input.file, "--json"],
      source: src

    loop_result = run.loop :fix_loop, max: 4, when_exhausted: :needs_engineer do |round|
      patch = run.agent :edit_cad,
        role: Roles::CadEngineer,
        in: Env::AgentBox,
        permissions: Permissions::EditPartsOnly,
        source: src,
        task: {
          file: input.file,
          review_pins: pins.value,
          previous_failures: round.previous_failures
        }

      ci = run.run_ci HardwarePr,
        source: patch.outputs.source

      case ci.outcome
      when :qualified
        round.finish candidate: patch.outputs.source, ci: ci.evidence
      else
        round.retry_with ci.evidence
      end
    end

    case loop_result.outcome
    when :finished
      run.command :resolve_pins,
        argv: ["parts", "notes", input.file, "--resolve-all"],
        source: loop_result.value.candidate

      run.finish :repaired,
        candidate: loop_result.value.candidate,
        proof: loop_result.value.ci
    when :needs_engineer
      run.finish :needs_engineer,
        attempts: loop_result.evidence
    end
  end
end
```

### Example 3 — Multi-Printer & Material Release Matrix (`ci/printer-matrix`)

```ruby
# .bowerbird/app/pipelines/printer_matrix.rb
# Proves a parametric kit fits and slices cleanly across multiple calibrated printers.
class PrinterMatrix < Bowerbird::Pipeline
  name "ci/printer-matrix"
  on :tag, :manual
  outcomes :release_ready
  limits max_parallel: 6, max_duration: 20.minutes
  defaults in: Env::PartsRunner

  PROFILES = [
    [:p1s_petg, "bambu-p1s",  "petg"],
    [:a1m_pla,  "bambu-a1m",  "pla"],
    [:mk4s_asa, "prusa-mk4s", "asa"],
    [:v24_abs,  "voron-24",   "abs"]
  ].freeze

  def steps(run)
    src = run.checkout

    matrix = run.parallel :printers do |p|
      PROFILES.each do |step_name, printer, material|
        p.command step_name,
          argv: [
            "parts", "check", "assembly.parts",
            "--printer", printer,
            "--material", material,
            "--strict", "--json"
          ],
          source: src
      end
    end

    slices = run.parallel :slice_all do |p|
      PROFILES.each do |step_name, printer, material|
        p.command :"slice_#{step_name}",
          argv: [
            "parts", "slice", "assembly.parts",
            "--printer", printer,
            "--material", material,
            "-o", "dist/#{printer}-#{material}.gcode"
          ],
          source: src,
          outputs: { gcode: "dist/#{printer}-#{material}.gcode" }
      end
    end

    run.finish :release_ready,
      proofs: matrix.evidence,
      gcode_bundles: slices.evidence
  end
end
```

### Example 4 — Idempotent Workshop Dispatch & Storefront Promotion (`release/pilot-print`)

```ruby
# .bowerbird/app/workflows/pilot_print.rb
# Qualifies a commit, checks live workshop filament/bin stock (DIYMapper/Abundance),
# asks a human to approve cost & diff renders, dispatches one idempotent print job,
# and records caliper sign-off.
class PilotPrint < Bowerbird::Workflow
  name "release/pilot-print"
  on :manual
  input Schemas::PilotPrintInput
  outcomes :printed_and_verified, :rejected, :out_of_stock
  policy Policies::PhysicalDispatch
  limits max_duration: 24.hours

  def steps(run, input)
    src = run.checkout ref: input.commit

    ci = run.run_ci HardwarePr, source: src

    stock = run.read :check_workshop_stock,
      connection: Connections::BeWorkshopInventory,
      bom: ci.value.artifacts.bom

    if !stock.value.in_stock
      run.finish :out_of_stock, missing: stock.value.missing_skus
    end

    decision = run.review :approve_physical_print,
      choices: [:approve, :reject],
      summary: {
        commit: input.commit,
        diff_png: ci.value.diff_png,
        filament_g: stock.value.filament_grams,
        bom_cost_eur: stock.value.bom_cost_eur,
        target: Targets::BeWorkshop::PrinterP1S
      }

    case decision.value.choice
    when :reject
      run.finish :rejected, reason: decision.value.note
    when :approve
      job = run.change :dispatch_print,
        in: Env::HardwareLabBe01,
        target: Targets::BeWorkshop::PrinterP1S,
        argv: ["parts", "print", "assembly.parts", "--printer", "bambu-p1s-be01", "--json"],
        source: src,
        once_per: [:pilot_print, input.commit, Targets::BeWorkshop::PrinterP1S]

      caliper = run.ask :verify_physical_fit,
        prompt: "Measure printed housing.seat bore & confirm 608-2RS slip fit",
        receipt: job.receipt

      run.finish :printed_and_verified,
        print_receipt: job.receipt,
        measured_fit: caliper.value
    end
  end
end
```

---

## Part 2: `parts` Self-CI Oracles (Keeping Vertical Integration Zero-Maintenance)

External tools (`OCCT`, `MARB`, `CalculiX`, `OrcaSlicer`) never ship inside the `parts` binary—they run strictly inside `tests/oracles/` in CI so coding agents verify every kernel, proof, FEA, slicer, and Rune shader change against mathematical ground truth.

### 1. OCCT STEP Round-Trip Oracle (`tests/oracles/step_occt_oracle.py`)
- Exports STEP AP214/AP242 from `parts build` → reimports via `OCP.STEPControl_Reader`.
- Asserts `BRepCheck_Analyzer(shape).IsValid()` (watertight manifold topology, valid co-edge senses).
- Asserts volume agreement `< 0.01%` and bounding-box agreement `< 0.01 mm` against `parts` native measurements.

### 2. Physical Proof & "Unknown Never Becomes Pass" Oracle (`crates/parts-proof/tests/`)
- Verifies horizontal bores never inherit vertical bore calibration (`#CAL!` + exit `1`).
- Verifies worst-case tolerance stackups catch binding bearings/inserts (`#FIT!` + exact suggested drawn Ø).
- Verifies colliding bolts/parts report exact overlap mm³ (`#CLASH!`).
- Nightly **MARB (101-part machine assembly)** regression run verifies assembly clash/gap/retention precision.

### 3. Direct B-Rep Slicer & G-Code Kinematic Oracle (`crates/parts-fab/tests/gcode_oracle.rs`)
- Parses every emitted `.gcode` line and checks:
  1. Zero extrusions outside bed bounds or inside printer exclusion zones (e.g., Bambu cutter corner).
  2. Volumetric flow `<= max_volumetric_speed_mm3_s` on every layer.
  3. Analytic cylindrical bores (`housing.seat`) emit native `G2`/`G3` arcs matching calibrated target radius within `< 0.005 mm`.
  4. Semantic seam constraints (`seam away from housing.front`) produce zero Z-seams on protected faces.

### 4. Anisotropic Print-Aware FEA Oracle (`crates/parts-sim/tests/fea_analytical_oracle.rs`)
- Closed-form cantilever beam deflection (`δ = FL³ / 3EI`, `< 3%` error) and root stress (`σ = 6FL / bh²`, `< 5%` error).
- Directional print test: same clip under 25 N load must fail Z-layer delamination upright (`SF < 1.0`) and pass flat-on-side (`SF > 2.5`).
- Nightly 20-part **CalculiX (`ccx`)** differential check.

### 5. Desktop & Headless Visual Parity Oracle (`crates/parts-cli/tests/ui_and_render_oracle.rs`)
- Pixel-identical parity (`perceptual_diff == 0.0`) between desktop Rune `Compositor` (`rune-headless`) and `parts render` CLI across all 4 tabs and 4 Omarchy themes.
- Projected world-point click hits exact semantic `FacePath` (`housing.seat`).
- Writing broken syntax into `.parts` displays error banner while keeping the last good 3D solid unchanged on screen.

### 6. Bowerbird Runner Tiering (Fast PRs vs. Heavy Nightlies)
- **Every PR (`bowerbird-ubuntu-24.04-4cpu`, ~2–4 min):** `cargo test --workspace --locked`, `cargo clippy -- -D warnings`, 50-part OCCT STEP smoke oracle, G-code kinematic oracle, `rune-headless` visual/picking oracle.
- **Nightly / `full-oracle` label (`bowerbird-ubuntu-24.04-8cpu`, ~15–25 min):** 5,000-case OCCT conformance corpus, 101-part MARB assembly oracle, 20-part CalculiX FEA differential check, property-based G-code fuzzer, and 50-task agent create-and-edit `.parts` benchmark.
