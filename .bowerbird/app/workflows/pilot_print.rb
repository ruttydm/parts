# frozen_string_literal: true

# Canonical Bowerbird Ruby v2.1 workflow: release/pilot-print
#
# Qualifies a commit via `HardwarePr`, verifies live workshop filament and BOM
# hardware stock, opens a human `run.review` approval gate with the spatial diff
# render and BOM cost, dispatches an idempotent print job (`once_per:`), and
# records physical caliper sign-off.
class PilotPrint < Bowerbird::Workflow
  name "release/pilot-print"
  on :manual
  input Schemas::PilotPrintInput
  outcomes :printed_and_verified, :rejected, :out_of_stock
  policy Policies::PhysicalDispatch
  limits max_duration: 24.hours

  TARGET_FILE = "assembly.parts".freeze

  def steps(run, input)
    src = run.checkout ref: input.commit

    ci = run.run_ci HardwarePr, source: src

    stock = run.read :check_workshop_stock,
      connection: Connections::BeWorkshopInventory,
      bom: ci.value.artifacts.bom

    unless stock.value.in_stock
      run.finish :out_of_stock,
        missing: stock.value.missing_skus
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
        argv: ["parts", "print", TARGET_FILE, "--printer", "bambu-p1s-be01", "--json"],
        source: src,
        once_per: [:pilot_print, input.commit, Targets::BeWorkshop::PrinterP1S]

      caliper = run.ask :verify_physical_fit,
        prompt: "Measure critical printed bores with calipers and confirm slip/press fit against BOM hardware",
        receipt: job.receipt

      run.finish :printed_and_verified,
        print_receipt: job.receipt,
        measured_fit: caliper.value
    end
  end
end
