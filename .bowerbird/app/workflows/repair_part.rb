# frozen_string_literal: true

# Canonical Bowerbird Ruby v2.1 workflow: factory/repair-part
#
# Reads human 3D viewport review pins (`parts notes --json`), runs a bounded
# CAD engineer agent for up to 4 rounds under `Permissions::EditPartsOnly`,
# re-runs `HardwarePr`, resolves addressed pins on pass, or escalates cleanly
# to a human engineer if the retry budget is exhausted.
class RepairPart < Bowerbird::Workflow
  name "factory/repair-part"
  on :manual, :webhook
  input Schemas::PartRepairInput
  outcomes :repaired, :needs_engineer
  policy Policies::BoundedHardwareAgent
  limits max_duration: 45.minutes

  MAX_ROUNDS = 4

  def steps(run, input)
    src = run.checkout ref: input.branch

    pins = run.command :read_pins,
      argv: ["parts", "notes", input.file, "--json"],
      source: src,
      outputs: { pins: "reports/pins.json" }

    loop_result = run.loop :fix_loop, max: MAX_ROUNDS, when_exhausted: :needs_engineer do |round|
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
    else
      run.finish :needs_engineer,
        attempts: loop_result.evidence,
        open_pins: pins.value
    end
  end
end
