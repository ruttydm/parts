# frozen_string_literal: true

# Canonical Bowerbird Ruby v2.1 pipeline: ci/hardware-pr
#
# Qualifies a hardware pull request with deterministic physical proofs,
# kinematic/anisotropic FEA simulation, direct B-rep slicing, spatial diff
# renders, independent visual judgment, and an immutable manufacturing bundle.
class HardwarePr < Bowerbird::Pipeline
  name "ci/hardware-pr"
  on :pull_request, :push, :manual
  outcomes :qualified, :needs_human_review
  limits max_parallel: 8, max_duration: 30.minutes
  defaults in: Env::PartsRunner, timeout: 10.minutes
  concurrency :hardware_pr, per: :ref, cancel_in_progress: true

  TARGET_FILE  = "assembly.parts".freeze
  BASE_FORMATS = "3mf,step,bom,pdf".freeze

  def steps(run)
    src = run.checkout

    # 1. Deterministic physical proof, simulation, B-rep slicing, and diff metrics in parallel
    checks = run.parallel :verify do |p|
      p.command :proof,
        argv: ["parts", "check", TARGET_FILE, "--strict", "--json"],
        source: src,
        outputs: { report: "reports/proof.json" }

      p.command :try_it,
        argv: ["parts", "try", TARGET_FILE, "--test", "all", "--fea", "--json"],
        source: src,
        outputs: { sim: "reports/try-it.json" }

      p.command :slice_check,
        argv: ["parts", "slice", TARGET_FILE, "--auto-orient", "--reinforce-fea", "--json"],
        source: src,
        outputs: { slice: "reports/slice.json" }

      p.command :diff_metrics,
        argv: ["parts", "diff", TARGET_FILE, "--against", "origin/main", "--json"],
        source: src,
        outputs: { diff: "reports/diff.json" }
    end

    # 2. Headless wgpu renders (pixel-identical to the desktop Rune review studio)
    renders = run.parallel :renders do |p|
      p.command :spatial_diff,
        argv: ["parts", "render", TARGET_FILE, "--views", "quad", "--changes", "-o", "reports/diff.png"],
        source: src,
        outputs: { png: "reports/diff.png" }

      p.command :dfm_heatmap,
        argv: ["parts", "render", TARGET_FILE, "--views", "quad", "--dfm", "-o", "reports/dfm.png"],
        source: src,
        outputs: { png: "reports/dfm.png" }

      p.command :fea_heatmap,
        argv: ["parts", "render", TARGET_FILE, "--views", "quad", "--fea", "-o", "reports/fea.png"],
        source: src,
        outputs: { png: "reports/fea.png" }
    end

    # 3. Independent visual judge catches ergonomic/seam regressions pure math misses
    verdict = run.judge :visual_sanity,
      rubric: Rubrics::MechanicalDesignReview,
      inputs: {
        diff_image: renders.spatial_diff.outputs.png,
        dfm_image: renders.dfm_heatmap.outputs.png,
        fea_image: renders.fea_heatmap.outputs.png,
        diff_metrics: checks.diff_metrics.outputs.diff,
        proof_report: checks.proof.outputs.report,
        sim_report: checks.try_it.outputs.sim
      }

    # 4. Build immutable, commit-bound manufacturing bundle (+ DXF/URDF when applicable)
    formats = [BASE_FORMATS]
    bundle_outputs = {
      threemf: "dist/assembly.3mf",
      step: "dist/assembly.step",
      bom: "dist/bom.toml",
      guide: "dist/assembly-guide.pdf"
    }

    proof_meta = checks.proof.value
    sim_meta   = checks.try_it.value

    if proof_meta.respond_to?(:has_sheet_metal) && proof_meta.has_sheet_metal
      formats << "dxf"
      bundle_outputs[:dxf] = "dist/assembly-flat.dxf"
    end

    if sim_meta.respond_to?(:has_joints) && sim_meta.has_joints
      formats << "urdf"
      bundle_outputs[:urdf] = "dist/assembly.urdf"
    end

    bundle = run.command :build_bundle,
      argv: ["parts", "build", TARGET_FILE, "--format", formats.join(","), "-o", "dist/"],
      source: src,
      outputs: bundle_outputs

    case verdict.value.decision
    when :pass
      run.finish :qualified,
        evidence: checks.evidence,
        diff_png: renders.spatial_diff.outputs.png,
        dfm_png: renders.dfm_heatmap.outputs.png,
        fea_png: renders.fea_heatmap.outputs.png,
        artifacts: bundle.outputs
    else
      run.finish :needs_human_review,
        notes: verdict.value.findings,
        evidence: checks.evidence,
        diff_png: renders.spatial_diff.outputs.png,
        dfm_png: renders.dfm_heatmap.outputs.png,
        fea_png: renders.fea_heatmap.outputs.png,
        artifacts: bundle.outputs
    end
  end
end
