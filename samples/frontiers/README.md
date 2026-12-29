# Frontiers

Ten offline Parts 4 assemblies for exploring geometry, simulation and manufacturing.
Run the command in each row from this directory with `parts` on your path. Add
`--json` for machine-readable results. Each command checks one aspect of the model.
The [gallery oracle](../../crates/parts-cli/tests/frontiers_gallery_oracle.rs) runs
the component-specific checks described below.

| Design | Real physics exercised | Parts | Mass (g) | CLI verification command |
| --- | --- | ---: | ---: | --- |
| [Keel · truncated aerospike](aerospike-thruster.parts) | 12 W injector heat transfer, five-axis flange machining | 119 | 2651.86 | `parts factory aerospike-thruster.parts` |
| [Meridian · tokamak sector](tokamak-sector.parts) | Solenoid field, magnetic keeper pull, 8 W cold bench, graded gyroid | 169 | 9249.16 | `parts factory tokamak-sector.parts` |
| [Mistral · Hall thruster](ion-thruster.parts) | 300 V DC load, 12S converter input, 8 mm pad spacing requirement | 59 | 2702.82 | `parts board ion-thruster.parts` |
| [Strider · planetary hip drive](exo-actuator.parts) | 6S power, closed-loop joint dynamics, five-axis arm machining | 43 | 721.95 | `parts sim exo-actuator.parts` |
| [Selene · lunar wheel](lunar-wheel.parts) | Diamond lattice, rocker machining, cleat and temperature matrix | 57 | 2058.89 | `parts test lunar-wheel.parttest` |
| [Tern · optical 3U CubeSat](cubesat-3u.parts) | Flywheel turning, tracker field of view, 2.4 GHz antenna clearance | 146 | 2976.08 | `parts rf cubesat-3u.parts` |
| [Kestrel · coaxial fan](vtol-fan-pod.parts) | 12S feed, blade loads, flutter and acoustic transfer | 68 | 2275.55 | `parts aero vtol-fan-pod.parts --rpm 4200` |
| [Hadal · deep-sea pod](abyss-pod.parts) | Refraction and field of view through a PMMA hemisphere | 50 | 5474.45 | `parts optics abyss-pod.parts` |
| [Chirality · tendon hand](dexterous-hand.parts) | 14-axis grasp, harness bending fatigue, TPU rib draft and fill | 63 | 539.84 | `parts sim dexterous-hand.parts` |
| [Corona · Stirling core](arc-stirling-core.parts) | Displacer turning, total internal reflection, 10 W radiator | 98 | 3847.81 | `parts optics arc-stirling-core.parts` |

## Reproduce the checks

From the repository root, run

```sh
CARGO_INCREMENTAL=0 cargo test -p parts-cli --test frontiers_gallery_oracle -- --nocapture
```

The oracle checks both parsers, solid topology, each instance's triangle edges
welded on a 1 µm grid, batch costs at 1, 10 and 100 units, and decoded shaded
PNGs. It also checks that deliberately obstructed camera and antenna placements
and an excessive pad-spacing requirement trigger their diagnostics. Run the
wheel matrix separately for the six combinations of −100, 20 and 100 °C with
5 and 7 mm cleats.

## Reading the results

- **Geometry and mass.** Counts include patterned instances, imported components
  and routed wires. Mass comes from the default scene. The compiler uses fallback
  densities for some materials and a fixed density for TPMS meshes. These are
  comparative estimates. Closed individual solids can still intersect in the
  assembly. The CubeSat's 100 × 100 × 340 mm dimension applies to its rail frame.
- **Thermal and magnetic scope.** The three conjugate heat-transfer cases use
  forced air at 25 °C. The aerospike wraps represent tube envelopes. The tokamak
  test compares 24 circular turns at 1 A with a finite-solenoid calculation.
  Its pull rule applies to the blanket latch. Combustion, coolant flow and
  plasma confinement are outside these tests. The wheel CLI uses the default
  PETG calibration for geometric regression. Titanium qualification needs
  measured material data.
- **Power and motion.** The KiCad files contain representative pads and
  envelopes only. The oracle uses the measured wire routes and assumes an
  ideal return. It solves the Hall discharge separately and assumes 90%
  converter efficiency. Board traces have no specified cross sections.
  Component prices are illustrative. Hand fatigue models the copper sensor
  lead along the tendon path over 10,000 bends.
- **Optics and airflow.** The dome check uses air and acrylic. A depth of
  4,000 m is a design target with no pressure qualification. The fan oracle
  uses a single nine-blade rotor at 4,200 rpm and checks a 630 Hz blade-pass
  tone. The CLI aero command uses its default blade geometry. Neither model
  resolves the wake between counter-rotating stages.

These are CAD and solver fixtures. Fabrication, energization and deployment
require independent engineering review.
