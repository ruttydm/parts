# Deep Continuum, Aerospace & Tribology Physics Suite · v8.0.0

M15 adds eight pure-Rust engines to [parts-sim](../crates/parts-sim/src/lib.rs).
Each module declares `#![forbid(unsafe_code)]`. The engines add zero external
dependencies. They share the existing scene types and serialization support.
The `parts frontiers-verify` contract brings the ten [Frontiers assemblies](../samples/frontiers/README.md)
together as engineering testbeds.

Start with [Tern](../samples/frontiers/cubesat-3u.parts). The vibration
fixture treats the 2.9760751953125 kg CubeSat as a cantilever and reports
**16.711255234248615 g RMS** with no diagnostics. The orbital fixture
assigns its 146 parts separate temperatures. At 400 km and β = 0°, the
coldest node reaches **−79.840366 °C** in the 1,024-ray oracle (**−81.69 °C** under `frontiers-verify`'s faster interactive ray count), triggering `#RAD_COLD!`. The default
thermal network has no conductive links. Identify that node, add measured
joint conductances and repeat the cold case before sizing a heater.

## Eight engines and their public APIs

Each entry point takes a shared reference to a `SceneMesh` and another to
the listed input type. It returns the report by value. Use the same
unexploded mesh for analysis and display.
Read field suffixes before converting units. CAD lengths are in mm. Most
solver inputs use SI. Check diagnostics, selected parts and optional results
before comparing a scalar with a design requirement.

| Module | Scene entry point | Input → output |
|---|---|---|
| [parts_sim::stability](../crates/parts-sim/src/stability/mod.rs) | `analyze_stability` | `StabilitySpec` → `StabilityReport` |
| [parts_sim::dem](../crates/parts-sim/src/dem/mod.rs) | `analyze_granular_terramechanics` | `DemSpec` → `DemReport` |
| [parts_sim::tribology](../crates/parts-sim/src/tribology/mod.rs) | `analyze_tribology` | `TribologySpec` → `TribologyReport` |
| [parts_sim::vibro](../crates/parts-sim/src/vibro/mod.rs) | `analyze_vibro_qualification` | `VibroSpec` → `VibroReport` |
| [parts_sim::radiation](../crates/parts-sim/src/radiation/mod.rs) | `analyze_orbital_radiation` | `RadiationSpec` → `RadiationReport` |
| [parts_sim::magneto](../crates/parts-sim/src/magneto/mod.rs) | `analyze_nonlinear_magnetics` | `MagnetoSpec` → `MagnetoReport` |
| [parts_sim::wave_optics](../crates/parts-sim/src/wave_optics/mod.rs) | `analyze_wave_optics` | `WaveOpticsSpec` → `WaveOpticsReport` |
| [parts_sim::plasma](../crates/parts-sim/src/plasma/mod.rs) | `analyze_plasma_and_rarefied` | `PlasmaSpec` → `PlasmaReport` |

### 1. Buckling, snap-through and whirl

`ColumnSpec::assemble`, `assemble_frame` and `PanelSpec::assemble` supply
elastic and prestress matrices in N, mm and MPa. `BucklingMatrices::modes`
solves `[K + λ K_G]φ = 0` for compressive modes. A pinned column has
`Pcr = π²EI/L²`. The [scene adapter](../crates/parts-sim/src/stability/scene.rs)
applies the reference load separately to each member. Read `lambda_min`
for the elastic minimum and `buckle_sf` for adjusted capacity over load.

For an unstiffened isotropic cylinder, [ShellSpec::solve](../crates/parts-sim/src/stability/shell.rs)
uses `σcr = Et / (R√(3(1 − ν²)))` and the NASA SP-8007 axial knockdown
`γ = 0.099 + 0.901 exp(−√(R/t)/16)`. The scene compares local shell
capacity with global column buckling. For a two-bar arch, `ArchSpec::trace`
follows both folds with the Crisfield/Riks constraint
`Δu² + (load_scale_mm Δλ)² = Δs²`. The initial apex offset is stress free.

[RotorSpec::sweep](../crates/parts-sim/src/stability/rotor.rs) uses an
overhung rigid disk on a massless shaft with two translations and two
tilts. The gyroscopic matrix is skew-symmetric. Campbell frequencies are undamped.
The synchronous response includes damping.
Compare the forward and backward Campbell branches with 1× excitation.
ISO 1940 grade G gives residual eccentricity `e = G/Ωrated` in mm with
G in mm/s. Separation is the smallest `abs(rpm − critical)/critical`.

### 2. Granular contact, wheel traction and discharge

`DemWorld::step` advances 3D spheres with a kick–drift–kick update.
Keep `0 < dt < timestep_limit_s()`. [Hertz–Mindlin contact](../crates/parts-sim/src/dem/contact.rs)
combines `Fn = (4/3)E*√R* δ^(3/2)` with damping, tangential slip history,
a Coulomb limit and rolling resistance. Adhesive grain pairs follow the
JKR branch through tensile unloading. `jkr_pull_off_n` gives `3πγR*/2`
for work of adhesion γ. Rigid walls are nonadhesive.

[analyze_wheel](../crates/parts-sim/src/dem/wheel.rs) solves static and
driven force balance for a specified load **per wheel** at local gravity.
Bekker–Wong pressure starts at `p = (kc/b + kφ) zⁿ` with a slip correction
to the effective stiffness. Janosi–Hanamoto shear is
`τ = (c + p tan φ)(1 − exp(−j/K))` for shear displacement j. Use
`slip_sweep` to compare thrust less compaction and bulldozing resistance.

`analyze_hopper` checks the particle contact graph for a bridge. Compare
the Beverloo rate `Cρ√g max(D − kd, 0)^(5/2)` with the Jenike critical
diameter `Hσc/(ρg)`. Supply measured bulk strength separately from JKR
adhesion. A nonzero rate estimate can coexist with a stalled bed.

### 3. Contact stress, lubrication and life

`hertz_contact` resolves line or elliptical contact. `HertzReport::stress_at`
samples the subsurface axis. Maximum shear is half the spread of principal
stresses. The scene evaluates one representative contact per detected
family. Specify the mating curvature, material, load and sliding duty.

[ehl_film](../crates/parts-sim/src/tribology/film.rs) uses dimensionless
speed U, pressure–viscosity parameter G and load W. Dowson–Higginson line
contact gives `hmin/Rx = 2.65 U^0.70 G^0.54 W^−0.13`. Hamrock–Dowson point
contact uses `3.63 U^0.68 G^0.49 W^−0.073 (1 − exp(−0.68a/b))`.
`PointFilm::Speed067` selects the alternate speed exponent. `stribeck`
classifies `Λ = hmin/√(Rq₁² + Rq₂²)` as boundary below 1, mixed from 1
to below 3 and full film from 3. `blok_flash` adds the sliding heat rise
to bulk temperature and compares it with the lubricant scuff limit.

`archard_wear` returns depth `k pmean s/H` after sliding distance s.
For radial bearings, [iso281_life](../crates/parts-sim/src/tribology/life.rs)
uses `L10h = 10⁶(C/P)^p / (60 rpm)` with p = 3 for balls or 10/3 for
rollers. Modified life is `a₁ a_ISO L10h`. Below viscosity ratio κ = 0.1
the modification is undefined. [agma_2001](../crates/parts-sim/src/tribology/gear.rs)
uses factored tangential force Wt for gear root stress `Wt Kb/(b m J)`
and contact stress `Cp√(Wt/(b d I))`. Check both `s_f` and `s_h`.

### 4. Random vibration, shock and sound

[solve_psd](../crates/parts-sim/src/vibro/psd.rs) sums signed complex modal
transfers before squaring for a common base. Response variance is
`∫ S(f) abs(ΣHᵢ(f))² df`. For one narrow resonance, `miles_rms_g` gives
`√(π fn Q S(fn)/2)`. Profiles cover NASA GEVS, Falcon 9 MPE and MIL-STD-810H
truck vibration. `Falcon9Payload` rescales the MPE to 6.8 g RMS as a design
assumption. Supply measured modes to replace the equivalent beam.

`spectral_fatigue` uses stress moments `m₀, m₁, m₂, m₄` for Dirlik amplitude
statistics and Miner damage. `steinberg_damage` uses three amplitude bands
at 1σ, 2σ and 3σ. [smallwood_srs](../crates/parts-sim/src/vibro/shock.rs)
applies a ramp-invariant recursion to a sampled acceleration history and
compares peak absolute response with the shock response spectrum (SRS)
limit. `radiated_sound` integrates the Rayleigh radiation pattern of a
baffled rectangular panel. Sum `ρc A σrad v²rms` over frequency bands to
obtain sound power. The A-weighted power level references 1 pW. The
1 m pressure level references 20 µPa.

### 5. Orbital heat balance

[trace_view_factors](../crates/parts-sim/src/radiation/trace.rs) uses
quasi-Monte Carlo ray tracing with deterministic Halton samples. Each part
is one isothermal patch. Check reciprocity `Aᵢ F_ij = Aⱼ F_ji` and row
closure `Σⱼ F_ij + F_i,space = 1`. The open fraction includes directions
later assigned to the planetary disk.

[ThermalNetwork::radiosity](../crates/parts-sim/src/radiation/solver.rs)
solves `Jᵢ = εᵢσTᵢ⁴ + (1 − εᵢ)(Σⱼ F_ij Jⱼ + Hᵢ)` in kelvin for boundary
irradiance H. The inverse accounts for repeated reflections in the
Gebhart exchange calculation. Shortwave absorption uses its own optical
properties. `steady` solves equilibrium by Newton iteration. `step` advances
stored heat by implicit Euler with explicit conductance links.

`mli_emissivity` uses `εfoil/(2N + 1)` on the covered area. It omits seams
and spacer conduction. For circular LEO, set `u = √(1 − (R/(R+h))²)`.
`eclipse_fraction` returns `acos(u/cos β)/π` when `cos β > u` and zero
otherwise. Inspect the extrema of both β-angle runs, including eclipse.

### 6. Magnetic saturation, torque and losses

[solve_magnetostatic](../crates/parts-sim/src/magneto/fem.rs) uses linear
triangles for planar `A_z` or axisymmetric `A_φ`. Newton–Raphson iteration solves
`curl(ν curl A) = J` with nonlinear B–H reluctivity `ν = H/B` and tangent
`ν + 2B² dν/d(B²)` along the field. The material curves are reversible.
Check the residual and the peak element field.

`maxwell_torque_nm` integrates Maxwell stress tensor shear,
`T = Σ r Bn Bt ΔA/μ₀`. `PmRotor::load` samples a slotted thin gap over
angle for cogging torque. With skin depth `δ = 1/√(πfμσ)`, `EddyPlate::joule_w`
models induction heating by slab diffusion and `EddyPlate::brake` estimates
opposing torque with a shorted loop. `check_eddy_heat` compares `P Rθ`
with the temperature budget. For 3D filament coils, `biot_savart_t` sums
segment fields, `Coil::segment_forces_n` integrates `I dℓ × B` and
`hoop_stress_pa` uses magnetic pressure `B²/(2μ₀)` times radius over thickness.

### 7. Diffraction, coatings and laser windows

`fft_2d` uses radix-2 transforms. `propagate` multiplies the angular
spectrum by `exp(i z √(k² − kx² − ky²))` with evanescent decay, or uses
the Fresnel approximation. `fraunhofer` transforms a padded complex pupil.
[circular_pupil](../crates/parts-sim/src/wave_optics/pupil.rs) applies Noll
Zernike modes 1–15 in waves. The point spread function (PSF) integrates to
one. The incoherent modulation transfer function (MTF) is its Fourier
magnitude normalized at DC. Compare peak Strehl against the ideal pupil
with the same amplitude. `marechal_strehl` estimates `exp(−(2πσwaves)²)`.

`thin_film` multiplies 2×2 transfer matrices (TMM) for a planar coating
and reports reflected, transmitted and absorbed power fractions. The CAD
adapter clips the pupil to the selected window projected along Z.
[thermal_lens](../crates/parts-sim/src/wave_optics/thermal.rs) takes
Gaussian power after the coating. Beer–Lambert absorption heats a disk
with a cooled rim. The near-axis lens power is
`1/fth = Pabs [dn/dT + (n − 1)α] / (π k w²)` for beam radius w.
The full radial optical path difference contributes phase to the pupil.

### 8. Charged particles, grid erosion and rarefied gas

`boris_push` advances velocity or relativistic proper velocity `u = γv`
with electric half-kicks around a magnetic rotation. `trace_orbit` follows
the full trajectory in a prescribed field. Use `Particle::guiding_center`
to inspect drift and `confinement` to count passing, trapped and lost
tokamak launches over the chosen time window. A magnetic mirror of ratio
R has loss cone `asin(1/√R)`.

[solve_diode](../crates/parts-sim/src/plasma/pic.rs) deposits residence
time along cold ion trajectories and enforces zero emitter field. Compare
its electrostatic particle-in-cell (PIC) current density with
Child–Langmuir `J = (4ε₀/9)√(2q/m) ΔV^(3/2)/d²`. `Grid2d::advance` uses
cloud-in-cell deposition and a planar Poisson solve periodic in Y.
`analyze_thruster` combines charge-exchange probability and normal-incidence
`yamamura_tawara` sputter yield. Life is thickness divided by erosion rate.
The Rust `ThrusterSpec` uses a nonpositive accelerator electrode potential.

`Dsmc::step_periodic` implements Bird no-time-counter (NTC) collisions with
variable hard sphere (VHS) cross sections. Candidate pairs are accepted
with probability `σ(g)g / max(σg)` using a cell majorant. `simulate_plate`
compares sampled wall heat flux and drag with `free_molecular_flux`.
Check Knudsen number, collision count and wall impacts together.

## v8.0 contracts

### CLI and MCP

The [command schema](../crates/parts-cli/src/cli/schema.rs) adds **nine verbs**.
`parts rotor` aliases `parts buckle`. The [stdio server](../crates/parts-cli/src/mcp.rs)
adds nine tools for **53 total** (44 + 9). Use `tools/list` for argument
schemas. The first eight commands take a model target. Run the ninth from
the repository root or supply `--dir`.

| CLI | MCP tool | Inspect first |
|---|---|---|
| `parts buckle` / `parts rotor` | `parts_buckle` | `buckle_sf`, `whirl_margin_pct`, `members` |
| `parts dem` | `parts_dem` | `wheel` or `hopper`, `part_name` |
| `parts tribology` | `parts_tribology` | `gear_contact`, `bearing_contact`, `bearing` |
| `parts vibe` | `parts_vibe` | `psd`, `srs`, `sound` |
| `parts rad` | `parts_rad` | `hot`, `cold`, `t_min_c`, `t_max_c` |
| `parts mag` | `parts_mag` | `peak_b_t`, `eddy_power_w`, `hoop_stress_pa` |
| `parts wave-optics` | `parts_wave_optics` | `diffraction`, `coating`, `thermal` |
| `parts plasma` | `parts_plasma` | `thruster`, `tokamak`, `flow` |
| `parts frontiers-verify` | `parts_frontiers_verify` | `assemblies`, `assembly_count`, `watertight_count` |

```sh
dir=samples/frontiers
parts frontiers-verify --dir "$dir" --json
parts buckle "$dir/vtol-fan-pod.parts" --rpm 4200 --json
parts vibe "$dir/cubesat-3u.parts" --json
parts rad "$dir/cubesat-3u.parts" --beta-deg 0 --json
```

The [CLI adapter](../crates/parts-cli/src/cli/continuum_v8.rs) applies command
flags over declared values and then falls back to defaults. Use exit 0 for
a clean screen, 1 for reported findings and 2 for usage or input errors.
Inspect `diagnostics` even when an engine returns a finite metric. JSON
summarizes the run. The Rust reports retain the dense arrays.

### Declarations and rules

[parts_lang::parse_v8_declarations](../crates/parts-lang/src/v8_dsl.rs)
extracts eight optional blocks and twelve `V8MustRule` forms. Check `errors`
before using partial results. A declaration accepts braces or parentheses
once per kind. Supply bare numbers in the units named by the field, quoted
choices and literal booleans. Rules retain their original text and one-based
line number in the core document. These are parser fixture values, with
units required where shown.

```text
stability { bc: "fixed_pinned", axial_load_n: 500, rpm: 3600 }
dem(soil: "lunar_regolith", gravity_m_s2: 1.62, wheel_load_n: 30)
tribology { lubricant: "iso_vg68", roughness_um: 0.25, teeth: 24 }
vibro { profile: "nasa_gevs", q_factor: 10, duration_s: 120 }
radiation { orbit: "leo_400", beta_deg: -30, mli_layers: 12 }
magneto { core: "m19", ampere_turns: 450, air_gap_mm: 0.8 }
wave_optics { wavelength_nm: 532, aperture_mm: 20, focal_mm: 50 }
plasma { mode: "ion_thruster", propellant: "xe", grid: "molybdenum" }

must buckle_sf >= 2.0
must whirl_margin >= 15 %
must sinkage_ratio <= 0.15
must ehl_lambda >= 1.5
must bearing_life >= 10000 h
must vibe_damage <= 0.5
must rad_temp in -20 C .. 60 C
must rad_max <= 60 C
must rad_min >= -20 C
must b_field <= 1.6 T
must strehl >= 0.80
must sputter_life >= 15000 h
```

The [mechanical checks](../crates/parts-cli/src/cli/continuum_v8/mechanics.rs)
use the minimum Λ across available contacts, basic `L10h` for `bearing_life`
and the larger of Dirlik and Steinberg damage for `vibe_damage`. A failed
`ehl_lambda` rule also emits `#SCUFF!`. Check the message to distinguish
a film target from a flash-temperature failure. The `falcon9` profile
selects `Falcon9Payload`.

In the [field checks](../crates/parts-cli/src/cli/continuum_v8/fields.rs),
a single `beta_deg` sets both cycles to that angle. A positive `accel_v`
declaration gives the magnitude of the negative grid bias. The aperture
defaults to the smaller projected X/Y span of the named optic, or 10 mm
when no optic matches.

### Diagnostics and overlays

[DiagnosticCode::as_str](../crates/parts-proof/src/lib.rs) grows from
**53 to 70** entries. These 17 findings describe engine checks. A design
rule can impose a tighter limit. Inspect missing inputs and module-local
diagnostics such as `#REF!`, `#APPROX!` or `#OVERLOAD!` separately.

| Code | Trigger | Review |
|---|---|---|
| `#BUCKLE!` | Adjusted factor ≤ 1 | Check end restraint and shell imperfection. |
| `#WHIRL!` | Separation below 15% or the higher requested minimum | Inspect the 1× crossing and bearing stiffness. |
| `#SINKAGE!` | Sinkage/radius > 0.2 or drawbar pull ≤ 0 | Check wheel load, width, soil and slip. |
| `#ARCHING!` | Stalled bed, outlet at or below Jenike diameter, or zero Beverloo rate | Inspect the bridge and measured bulk strength. |
| `#SCUFF!` | Bulk plus flash temperature exceeds the lubricant limit | Check slide speed and cooling. |
| `#PITTING!` | Gear contact safety factor below 1.1 | Check load distribution and flank rating. |
| `#WEAR_LIFE!` | Excess wear, insufficient bearing life or undefined modification | Review hardness, duty, viscosity and contamination. |
| `#VIBE_PSD!` | 3σ stress exceeds allowable or either damage estimate reaches 1 | Inspect the dominant modes and exposure time. |
| `#SRS_EXCEED!` | SRS exceeds its limit curve | Locate the controlling frequency and check sampling. |
| `#RAD_HOT!` | Maximum above the upper limit | Review heat sources and radiator exposure. |
| `#RAD_COLD!` | Minimum below the lower limit | Check eclipse, conduction and heater authority. |
| `#SATURATION!` | Element field exceeds 90% of nominal saturation | Check the material curve, gap and current. |
| `#EDDY_HEAT!` | Estimated rise exceeds the thermal budget | Check ripple, conductor thickness and thermal resistance. |
| `#DIFFRACTION!` | Focal-plane Strehl below 0.8 | Inspect phase and pupil sampling. |
| `#THERMAL_LENS!` | Absolute shift exceeds the Rayleigh range or thermal Strehl falls below 0.8 | Check absorption and beam radius. |
| `#SPUTTER_LIFE!` | Predicted breakthrough precedes mission end | Review neutral pressure, grid material and thickness. |
| `#KNUDSEN_HEAT!` | Sampled wall heat flux exceeds the limit | Check gas state and wall accommodation. |

Pass `vertex_risk_01` in mesh order to the [renderer](../crates/parts-view/src/lib.rs).
The four [RenderMode IDs](../crates/parts-view/src/geometry.rs) use a
normalized field. A value of −1 preserves unsimulated context. An absent
field falls back to shaded rendering.

| ID | RenderMode | `--overlay` | Value shown |
|---:|---|---|---|
| 21 | `BuckleWhirl` | `buckle` | Member or rotor utilization |
| 22 | `TribologyContact` | `tribology` | Contact risk on selected faces or parts |
| 23 | `OrbitalRadiation` | `radiation` | Peak temperature scaled from 120 to 420 K and clamped |
| 24 | `MagneticPlasma` | `magneto` | Magnetic or plasma scalar supplied by the caller |

The temperature overlay uses each part's **maximum** over both cycles.
Look up `t_min_c` and the Rust report's sample history for a cold failure.

## Measured verification

All **89 tests** passed in ten oracle binaries, comprising **80 physics,
7 DSL and 2 headless render tests**. Each row gives a unique test filter
within its binary. Measurements retain the precision printed by the fixture.
Inequalities and expected outcomes record assertions where the test only
checks a bound or a diagnostic. These figures describe the solver fixtures,
including deliberate physical failures.

```sh
cargo test -p parts-sim --test stability_oracle --test dem_oracle \
  --test tribology_oracle --test vibro_oracle --test radiation_oracle \
  --test magneto_oracle --test wave_optics_oracle --test plasma_oracle \
  -- --nocapture --test-threads=1
cargo test -p parts-lang --test v8_dsl_oracle
VK_DRIVER_FILES=/usr/share/vulkan/icd.d/lvp_icd.json WGPU_BACKEND=vulkan \
  cargo test -p parts-view --test m15_render_modes_oracle
```

The last command selects Lavapipe on the verification host. Adjust the
Vulkan driver manifest path for other installations. To isolate one case,
run `cargo test -p parts-sim --test radiation_oracle real_3u -- --nocapture`.

### [Stability](../crates/parts-sim/tests/stability_oracle.rs) · 11

| Filter | Measurement or assertion |
|---|---|
| `disk_gyroscopic` | Equal polar and diametral inertia gave 3356.401777275 rpm critical speed, matching the analytical result. |
| `four_euler` | Pinned–pinned, fixed–free, fixed–pinned and fixed–fixed loads were 16580.96955407, 4145.23438302, 33920.71565336 and 66325.91474471 N. |
| `plate_and_cylindrical` | Plate reference 2530.66779515 N, cylinder mode 423.65927287 MPa. |
| `portal_frame` | First two factors 23.141314645 and 153.999936959, relative change under rotation < 1e−9. |
| `real_fan_pod` | At 4200 rpm, 20 members, λmin = 6.222947340 and separation 69.57827420732642%. Configured shaft geometry raised `#APPROX!`. |
| `repeated_compressive` | Two λ = 2 modes within 1e−10, absolute dot product < 1e−10. |
| `scene_shaft` | Ø12 × 300 mm at 10000 N triggered `#BUCKLE!`. NaN load left every scalar at −1. |
| `shell_scene` | Sleeve at 200000 N went from λ = 1.330962945 to adjusted factor 0.773649414. |
| `sp8007` | At R/t = 100, γ = 0.581270547 and adjusted stress 246.26065732 MPa. |
| `spherical_arc` | Two folds in 270 steps, maximum equilibrium residual 2.9913849175500218e−12 N. |
| `whirl_separation` | At 3542.92529034 rpm, G2.5 and G6.3 amplitudes were 0.3690547177436931 and 0.930017889 mm. |

### [DEM](../crates/parts-sim/tests/dem_oracle.rs) · 10

| Filter | Measurement or assertion |
|---|---|
| `analytic_bekker` | Static sinkage 0.008129801 m gave analytical load 7.9999999994 N. |
| `cad_hopper` | Measured bore 70 mm, Beverloo rate 1.997564996167451 kg/s. Explicit override gave 60 mm. |
| `cohesive_arch` | Jenike diameter 34.72427739962514 mm. The 24 mm outlet bridged with 0 of 57 discharged. Both 65 and 90 mm passed all 57. |
| `hertz_plane` | For restitution 0.5, 0.85 and 1, measured ratios were 0.499926101, 0.850035241 and 1.000000008. |
| `invalid_units` | A 1e6 N load raised both `#SINKAGE!` and `#OVERLOAD!`. Zero radius returned `#UNIT!`. |
| `jkr_tensile` | Peak 0.0047123881 N against 0.0047123890 N analytical pull-off. |
| `width_sweep` | Widening from 10 to 210 mm changed lunar drawbar pull from −0.3794030488323636 to 0.4121046377466251 N and sand pull from −5.2556329364763945 to 1.9039024011792556 N. |
| `oblique_impact` | Maximum momentum error 0 kg·m/s over 500 steps. A step at the limit returned `#TIMESTEP!`. |
| `selene_real` | Tread radius 90 mm, width 46 mm and slip 0.45 gave 9.2416097964022 mm sinkage and 1.0925205878023945 N drawbar pull. |
| `settling_column` | Repose angles rose from 5.37456° through 19.48219° to 24.79001° at constant mass 0.06400 kg. |

### [Tribology](../crates/parts-sim/tests/tribology_oracle.rs) · 9

| Filter | Measurement or assertion |
|---|---|
| `agma_pitting` | Plastic SH/SF = 0.30794/0.09486. Steel SH/SF = 2.53054/6.64032. |
| `archard_linearity` | Base, double load, double distance and double hardness gave 10.0, 20.0, 20.0 and 5.0 µm wear. |
| `blok_scuff` | Dry contact 637.79367 °C, PAO 74.99910 °C. |
| `elliptic_integrals` | Semiaxes 666.88066 and 333.44033 µm, peak pressure 2147.2130 MPa, peak shear at z/b = 0.630558. |
| `film_speed` | At 1 m/s and 40 °C, speed exponents 0.70, 0.67 and 0.68 gave 0.4067963, 0.1926205 and 0.1509526 µm film. |
| `invalid_inputs` | Two zero roughnesses raised `#APPROX!`. At 0 cSt the modified life was absent and the duty failed. |
| `johnson_steel` | Line and sphere peak shear ratios τ/p₀ = 0.30028311 and 0.31002050 at z/b = 0.78615137 and 0.48086448. |
| `radial_life` | Doubling load divided ball and roller L10h by 8.00000000 and 10.07936840. Hot κ = 0.1800 gave a_ISO = 0.184752. |
| `real_cad_contact` | Active vertices were 4608/14232 on the bearing block, 1542/10782 on the latch and 20532/67616 on Strider. |

### [Vibration](../crates/parts-sim/tests/vibro_oracle.rs) · 10

| Filter | Measurement or assertion |
|---|---|
| `bracket_miner` | At 48 h the 180 Hz bracket gave Dirlik damage 1.4108840585952844 despite 3σ stress of only 90.06575618360851 MPa against 500 MPa allowable. |
| `cubesat_qualification` | Ten modes, first at 222.6692474682589 Hz, 3σ stress 0.4346547359860763 MPa and LWA 82.18670057802498 dB. |
| `exact_spectral` | Single-line Dirlik damage matched the 600-cycle analytical limit within 1e−12 relative. A 500 Hz oscillator at 1000 Hz sampling was rejected. |
| `finite_panel` | Coincidence 6056.05147115643 Hz, radiated power 0.00032503615664690547 W. |
| `half_sine` | Peak 165.15140734729113 g at 73.94257259982545 Hz against 165.15151817779295 g analytical. |
| `miles_and` | White input gave 17.72747636153704 g RMS against Miles 17.72453850905516 g. Opposing modal gains cancelled stress. |
| `pyroshock` | Worst SRS/limit = 3.4190639338025783, raising `#SRS_EXCEED!`. |
| `qualification_profiles` | GEVS 14.1356137191, Falcon 9 payload 6.8000000000, Falcon 9 MPE 5.1330516620 and truck 2.2437227474 g RMS. |
| `rayleigh_limit` | Bimodal PDF area 0.9999999964646498, integrated damage 0.000014271513764575216 against 0.000014271513764576215 analytical. |
| `steinberg_three` | Three-band damage 0.143114400000 matched the independent sum. |

### [Radiation](../crates/parts-sim/tests/radiation_oracle.rs) · 12

| Filter | Measurement or assertion |
|---|---|
| `blocker_removes` | Starting at 100 K, the shaded plate cooled and finished the first interval more than 10 K below the lit plate. |
| `closed_black` | With 10 W for 5 s, the two temperatures summed to 600.5 K within 1e−9 K. |
| `concentric_gray` | Net exchange 14429.3453604455 W against 14429.3453604454 W analytical, balance −3.637978807091713e−12 W. |
| `coupled_steady` | Recovered 340 and 320 K within 1e−8 K with conduction and 25% mutual view. |
| `eclipse_geometry` | At 400 km, 36.10777847 min of shadow per 92.56040452 min at β = 0°. No shadow at ±75°. |
| `howell_square` | Ray-traced F₁₂ = 0.1996078491 against 0.1998248957 analytical, 0.108618% error and zero reciprocity residual. |
| `invalid_inputs` | Empty scene produced no hot samples and a diagnostic. Zero-second step rejected. |
| `planetary_disk` | GEO disk fraction 0.02294922 against 0.02288238 analytical. Lunar range −178.150000 to 119.626872 °C. |
| `real_3u` | Two orbits at 32 steps/orbit, 1024 rays/part and 24 sun samples gave hot −50.382335 to 29.244717 °C and cold −79.840366 to 25.914538 °C. |
| `solar_sphere` | White paint 196.802950644 K and bare aluminum 366.291561225 K at equilibrium. |
| `survival_heater` | Bare aluminum reached 93.663267 °C. White paint, 20 layers and 10 W heating kept the β = 0° run at 4.439239 to 20.000000 °C. |
| `twenty_layer` | At 300 K and 1 m², heat leak fell from 404.18428583 to 9.85815331 W, a factor of 41. |

### [Magnetics](../crates/parts-sim/tests/magneto_oracle.rs) · 9

| Filter | Measurement or assertion |
|---|---|
| `cad_magnetic` | Meridian peak 0.034797351711602795 T, Strider 1.847413528306134 T with `#SATURATION!` and actuator pod 0.4487701553844198 T. |
| `circular_helmholtz` | Ring 2.094815753294972 T, Helmholtz pair 2.9974949928236407 T and toroidal mean 2.4000000042446517 T against 2.4 T. |
| `copper_skin` | At 50 and 10000 Hz copper depths were 9.21959830950017 and 0.65192404844636 mm. Peak braking torque −4.921171988908168 N·m. |
| `diffusion_limits` | Thin and thick losses 0.006127379395576382 and 2037.2626513948626 W. Rise 203.72626513948626 K raised `#EDDY_HEAT!`. |
| `material_incremental` | Five material curves, 1600 points each. Positive incremental reluctivity agreed with finite differences to 1e−4 relative. |
| `maxwell_virtual` | Stress tensor −16.833188207923733 N·m against virtual work −16.83318820333568 N·m. Cogging gave 24 cycles for 12 slots and 8 for 8. |
| `planar_current` | Planar centre potential μ₀·10⁶/12 and axial field μ₀·10⁶ within 1e−12 relative. Radial magnitude < 1e−12 T. |
| `split_c_core` | At 1800 A·turns, gap field 1.722104307 T against linear 2.097716844 T, residual 2.9537634469385246e−10 after 8 steps. |
| `tf_lorentz` | At 12 T, pressure 57295779.51308232 Pa, hoop stress 1718873385.3924694 Pa and integrated radial load 539986446.2630054 N/m. |

### [Wave optics](../crates/parts-sim/tests/wave_optics_oracle.rs) · 10

| Filter | Measurement or assertion |
|---|---|
| `ar_and_nine` | AR reflectance 1.2728543194167635e−32. Nine-pair Bragg reflectance 0.999498702639 and transmittance 0.000501297361. |
| `brewster_total` | Brewster TM reflectance 1.0014835710813626e−32. Both polarizations gave zero transmission under total internal reflection. |
| `circular_incoherent` | Half-cutoff MTF 0.390486725664 against 0.391002218956 at 90909.090909 cycles/m. |
| `first_dark` | First dark ring 6.7299901804759346e−6 m against 6.71e−6 m, encircled fraction 0.8377895103. |
| `gaussian_thermal` | ZnSe absorbed 9.9750416146 W, giving rise 39.5945159495 K, focal length 0.3195553477 m and Strehl 0.1478546606. |
| `noll_orthonormality` | Maximum error in the 15 × 15 Gram matrix 1.907340993057005e−5. |
| `plane_wave` | Angular-spectrum transfer errors 2.9893669801409083e−16 for one cycle and 2.16256793371129e−16 for four cycles with evanescent decay. |
| `real_cad_window` | The 8 × 6 mm window gave 48.000000 mm² clear area and hot Strehl 0.1879483347. Both optical diagnostics fired. |
| `rectangular_parseval` | On 128 × 64 samples, relative energy error 7.882583474838611e−15 and maximum round-trip error 1.2212453270876722e−15. |
| `spherical_strehl` | At 0.075 waves of Z11, FFT Strehl 0.7979723625 and radial integral 0.7980447848 fell below 0.8 while Maréchal gave 0.8008624264. |

### [Plasma and rarefied flow](../crates/parts-sim/tests/plasma_oracle.rs) · 9

| Filter | Measurement or assertion |
|---|---|
| `cex_grid` | At 0.02 Pa, molybdenum at −300 V gave 8232.564769908962 h and pyrolytic carbon at −250 V gave 897657.5725102017 h. Both material and bias changed. |
| `cyclotron_and` | Maximum relative drift in u² was 6.661338147750939e−15 for classical and 9.547918011776346e−15 for relativistic motion. |
| `hypersonic_wall` | At Kn = 9949.72425427504, sampled heat flux 13.199832537682937 W/m² against free molecular 13.17806361154161 W/m². At Kn = 0.994972425427504 the sample reached 103127.55235369722 W/m². |
| `mirror_loss` | Loss cone 30°. A 35° launch reversed twice and a 25° launch escaped with zero reversals. |
| `mistral_mesh` | Default beam on 56604 vertices gave 0.03154883230558356 N thrust and 3909.346672357011 s specific impulse. |
| `ntc_thermalization` | 38708 collisions gave kurtosis 3.0229517517887095 and relative energy drift 2.3314683517128287e−15. |
| `planar_cic` | On a 16 × 8 grid, four nodes received charge, relative charge error < 1e−12 and discrete Poisson residual < 2e−6. |
| `space_charge` | Xe⁺ at 1200 V across 1 mm gave 201.5843902138 A/m² in 33 iterations against Child–Langmuir 198.3183684434 A/m². |
| `toroidal_drift` | At q = 3, contained fraction 1, trapped 0.75 and passing 0.25. With only toroidal field, drift was 1643.715563970585 m/s. |

### [Language](../crates/parts-lang/tests/v8_dsl_oracle.rs) · 7

| Filter | Assertion |
|---|---|
| `all_supported` | Accepted all enumerated choices, including G1.0, G2.5 and G6.3. |
| `calls_match` | Calls and braces yielded equal declarations for all eight blocks on lines 2–9. |
| `every_header` | Headers 1, 3, 4, 6, 7 and 8 retained 15 rules with earlier declarations present. |
| `extraction_accumulates` | Six errors retained valid slip 0.5 on line 7 and a 25 h bearing rule. |
| `full_document` | Twelve raw rules retained text and line numbers. One watertight mount rebuilt at 60 and 72 mm. |
| `invalid_statements` | Both parsers returned identical line 2 errors for 49 invalid statements. |
| `partial_blocks` | Four raw rules produced three typed rules. Zero MLI layers and false knockdown survived extraction. |

### [Lavapipe rendering](../crates/parts-view/tests/m15_render_modes_oracle.rs) · 2

| Filter | Assertion |
|---|---|
| `continuum_ramps` | Four 320 × 200 RGBA8 modes. For each pair, more than half of the 56 × 48 interior pixels differed by over 20 in at least one RGB channel. The right half matched `MoldFill` byte for byte. |
| `missing_fields` | With no scalar values, all four decoded images matched `Shaded` exactly. |

## Frontiers verification matrix

The [fixed manifest](../crates/parts-cli/src/cli/continuum_v8/frontiers.rs)
runs 13 assessments across ten assemblies. With `parts 8.0.0`, the command
above found **872 parts and 10/10 watertight assemblies**. Seven rows had
no diagnostics. Three required review, so the aggregate returned **exit 1**
and `passed: false`. Check each row's `engines`, `metrics` and `diagnostics`.
A missing file stays in the matrix with `#REF!`.

| Assembly | Parts | M15 engines and CLI verbs | Measured screen |
|---|---:|---|---|
| [Hadal · deep-sea pod](../samples/frontiers/abyss-pod.parts) | 50 | `wave_optics` via `wave-optics` | Projected window area 3622.1862208968455 mm², Strehl 1. |
| [Keel · truncated aerospike](../samples/frontiers/aerospike-thruster.parts) | 119 | `vibro` via `vibe` | Equivalent beam response 24.23297282554802 g RMS. |
| [Corona · Stirling core](../samples/frontiers/arc-stirling-core.parts) | 98 | `wave_optics` via `wave-optics` | Annular diffuser area 3261.3586252392606 mm², Strehl 1. |
| [Tern · optical 3U CubeSat](../samples/frontiers/cubesat-3u.parts) | 146 | `radiation` via `rad` and `vibro` via `vibe` | −81.68751779597693 to 32.20713901891952 °C, `#RAD_COLD!`. Vibration 16.711255234248615 g RMS. |
| [Chirality · tendon hand](../samples/frontiers/dexterous-hand.parts) | 63 | `vibro` via `vibe` | Equivalent beam response 21.11840863589681 g RMS. |
| [Strider · planetary hip drive](../samples/frontiers/exo-actuator.parts) | 43 | `tribology` and `magneto` via `mag` | Minimum Λ = 1.45798376321369. Core peak 1.847413528306134 T, `#SATURATION!`. |
| [Mistral · Hall thruster](../samples/frontiers/ion-thruster.parts) | 59 | `plasma` in `ion_thruster` mode | Prescribed grid model gave 0.03154883230558356 N and 3909.346672357011 s specific impulse. |
| [Selene · lunar wheel](../samples/frontiers/lunar-wheel.parts) | 57 | `dem` | Sinkage/radius 0.10268455329335778, drawbar pull 1.0925205878023945 N. |
| [Meridian · tokamak sector](../samples/frontiers/tokamak-sector.parts) | 169 | `magneto` via `mag` and `plasma` in `tokamak` mode | Bore peak 0.034797351711602795 T. Separate orbit model contained all launches, trapped fraction 0.75. |
| [Kestrel · coaxial fan](../samples/frontiers/vtol-fan-pod.parts) | 68 | `stability` via `buckle` | Buckling factor 6.2229473403743745, whirl margin 69.57827420732642%. No solid shaft identified, `#APPROX!`. |

Tern's two reported minima come from different sampling budgets.
The [CLI radiation screen](../crates/parts-cli/src/cli/continuum_v8/fields.rs)
uses one orbit, 12 steps, 128 rays per part and eight sunlight samples.
The physics oracle uses two orbits, 32 steps each, 1024 rays per part and
24 sunlight samples. Both miss the 0 °C floor. Refine the time step and
ray count independently and check cycle-to-cycle convergence.

## Modeling scope and qualification

1. **Structures and mechanisms.** Confirm the load path, restraint,
   imperfections and measured rotor inertia. Correlate buckling and whirl
   with nonlinear structural analysis and instrumented load and spin tests.
   Kestrel's configured shaft leaves a geometry assumption open. For Selene,
   calibrate the soil law and grain contact parameters on representative
   material and compare against wheel tests at the intended load and slip.
2. **Contact and service life.** Measure roughness, viscosity at operating
   temperature, hardness and the duty spectrum. Validate gear and bearing
   ratings on AGMA/ISO dynamometer rigs with measured wear, contact pattern,
   lubricant temperature and contamination. A projected family value cannot
   resolve load sharing across individual planets.
3. **Flight environments.** Replace the beam, panel, pulse and spectrum
   presets with measured modes and mission-specific requirements. For NASA
   or ESA flight qualification, use an accredited laboratory for the
   applicable shaker, shock, thermal-vacuum and thermal-balance campaigns.
   Correlate the temperature histories with instrumented hardware, actual
   coatings, blanket penetrations, contacts, attitude and operating power.
4. **Fields and optics.** Validate saturated cores and coil forces with
   measured B–H data and full 3D electromagnetic analysis. Meridian uses
   prescribed particle fields. Mistral uses a gridded beam surrogate for a
   Hall thruster assembly. Resolve discharge, plume, erosion and wall
   coupling with full 3D plasma multiphysics and vacuum tests. Check windows
   on an optical bench with the actual substrate and thermal boundary.
   Hadal's scalar pupil cannot establish pressure integrity or image quality
   through a submerged curved dome.
