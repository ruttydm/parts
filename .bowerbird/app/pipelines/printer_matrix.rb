# frozen_string_literal: true

# Canonical Bowerbird Ruby v2.1 pipeline: ci/printer-matrix
#
# Qualifies tolerances and generates verified direct B-rep G-code across
# multiple calibrated printer and filament profiles in parallel.
class PrinterMatrix < Bowerbird::Pipeline
  name "ci/printer-matrix"
  on :tag, :manual
  outcomes :release_ready
  limits max_parallel: 6, max_duration: 20.minutes
  defaults in: Env::PartsRunner, timeout: 10.minutes

  TARGET_FILE = "assembly.parts".freeze

  PROFILES = [
    [:p1s_petg, "bambu-p1s",  "petg"],
    [:a1m_pla,  "bambu-a1m",  "pla"],
    [:mk4s_asa, "prusa-mk4s", "asa"],
    [:v24_abs,  "voron-24",   "abs"]
  ].freeze

  def steps(run)
    src = run.checkout

    # 1. Verify calibrated clearances, walls, and DFM rules across all profiles
    matrix = run.parallel :printers do |p|
      PROFILES.each do |step_name, printer, material|
        p.command step_name,
          argv: [
            "parts", "check", TARGET_FILE,
            "--printer", printer,
            "--material", material,
            "--strict", "--json"
          ],
          source: src,
          outputs: { report: "reports/proof-#{printer}-#{material}.json" }
      end
    end

    # 2. Slice direct B-rep toolpaths with FEA reinforcement and auto-orientation
    slices = run.parallel :slice_all do |p|
      PROFILES.each do |step_name, printer, material|
        gcode_path = "dist/#{printer}-#{material}.gcode"
        p.command :"slice_#{step_name}",
          argv: [
            "parts", "slice", TARGET_FILE,
            "--printer", printer,
            "--material", material,
            "--auto-orient",
            "--reinforce-fea",
            "--json",
            "-o", gcode_path
          ],
          source: src,
          outputs: {
            gcode: gcode_path,
            report: "reports/slice-#{printer}-#{material}.json"
          }
      end
    end

    run.finish :release_ready,
      proofs: matrix.evidence,
      gcode_bundles: slices.evidence
  end
end
