# Frontier multi-physics · v6.0.0

Open the [EV battery module](../samples/ev-battery-module/ev-battery-module.parts).
Move `barrier_mm` from 3 to 5 mm. The eight Ø21 × 70 mm cells stay on
27 mm centres. Each side of the aerogel now has (27 − 21 − 5) / 2 = 0.5 mm
clearance. Six fins shorten against the wider spine. The 22 mm carrier
openings, four positive straps and BMS mounting pattern stay fixed.

The front skin is removed for inspection. The cold plate has two Ø8 mm ports
and a U-shaped passage under the spreader. Eight M4×12 screws seat on the
6061-T6 lid. Increasing `lid_wall` raises the heads and reduces engagement.
The recessed 2 mm EPDM strip fills a 1.5 mm gap at the nominal 0.5 mm
squeeze. `bolt_pitch` moves the outer screws on both long edges, their
clearance holes and their matching flange bores together.

## Reproduce the review

Run from the repository root with a v6 binary on PATH.

```sh
dir=samples/ev-battery-module
module="$dir/ev-battery-module.parts"
parts check "$module" --json
parts test "$dir/ev-battery-module.parttest" --json
parts board "$module" --min-creepage 3.2 --json
```

1. Call `parts_lang::parse_parts(source, Some(path))` on the root. Reject
   parse failures and nonempty `unit_errors` or `ref_errors`. Read the
   [v6 declarations](../crates/parts-lang/src/v6_dsl.rs) with
   `parse_v6_declarations(source)` and inspect `errors`. The sample keeps the
   `parts 3` geometry header. The two additive blocks describe nominal
   screening inputs. Their numeric literals stay fixed when a slider moves.
2. Build with `build_scene_from_path(path)`. For changed dimensions use
   `build_scene_for_doc(&doc, &params, 0.)`. Resolve each
   [review pin](../samples/ev-battery-module/ev-battery-module.view.toml)
   and both ends of each conductor against the new mesh. Pass the same
   parameter map to `parts_proof::evaluate`.
3. Inspect the domain report for each scenario. Keep solver inputs, units,
   mesh resolution, boundary conditions and diagnostics with the results.
   Normalized vertex fields are display values. Read dimensional extrema
   from the report. An empty field or an unresolved feature cannot establish
   a pass.

The nominal scene contains **100 closed bodies**, 41,532 vertices and
**1,253.99 g** of modeled mass. All 19 base checks passed with zero clashes.
A separate sweep rebuilt all 400 combinations of the four sliders at their declared steps.
Every combination passed with all three pins resolved and zero clashes.
The [unrouted KiCad fixture](../samples/ev-battery-module/bms-controller.kicad_pcb)
has 33 HV-to-reference pad pairs. J1 sets the minimum at 7.2 − 3.8 = 3.4 mm
against a 3.2 mm requirement. The 12 AWG lead reached R16.76 mm against
R16 mm. The 22 AWG sense lead runs straight. Both routes measured 1.10 mm
minimum obstacle clearance.

The [nine-case matrix](../samples/ev-battery-module/ev-battery-module.parttest)
crosses −20, 25 and 60 °C with 1, 3 and 5 mm barriers. All nine cases
passed. The [testbench](../crates/parts-proof/src/testbench.rs) scales length
parameters by the default PETG profile and measures mass before scaling.
This checks geometric regressions only. Obtain PA12-CF calibration and
material-specific expansion data for production work. The
[density lookup](../crates/parts-lang/src/eval/material.rs) falls back to
PETG for unrecognized labels including NMC-811 and silica aerogel. Use the
cell and sheet supplier masses for a weight budget.

## M12 interfaces

The following table defines the v6 command and MCP contract. The last column
names the corresponding Rust entry point under `parts_sim`. Check the
installed command help and MCP `tools/list` for availability in a given build.

| Engine | CLI verb | MCP tool | Solver entry point |
| --- | --- | --- | --- |
| P12.1 | `parts em` | `parts_em` | `em_fdtd::analyze_enclosure_emi` |
| P12.2 | `parts mpm` | `parts_mpm` | `mpm_sph::simulate_mpm_impact`, `simulate_sph_slosh` |
| P12.3 | `parts multiphase` | `parts_multiphase` | `multiphase::analyze_multiphase_and_seal` |
| P12.4 | `parts battery` | `parts_battery` | `battery::analyze_battery_pack` |
| P12.5 | `parts iga` | `parts_iga` | `iga::analyze_nurbs_iga` |
| P12.6 | `parts compressible` | `parts_compressible` | `compressible::analyze_compressible_flow` |
| P12.7 | `parts durability` | `parts_durability` | `durability::analyze_durability_10yr` |
| P12.8 | `parts train-surrogate` | `parts_train_surrogate` | `surrogate::distill_surrogate_for_doc` |

The [MCP server](../crates/parts-cli/src/mcp.rs) uses newline-delimited
JSON-RPC over stdio. The v6.1 contract includes 34 tools. It adds
`parts_hand_status` and `parts_xr_status` to the eight above and these
24 existing tools.

| Scope | Tools |
| --- | --- |
| Review | `parts_check`, `parts_inspect`, `parts_render`, `parts_diff`, `parts_notes`, `parts_review`, `parts_pr_pack` |
| Design | `parts_set`, `parts_measure`, `parts_drawing`, `parts_decompile`, `parts_solve`, `parts_optimize` |
| Simulation and electronics | `parts_try`, `parts_multiphysics`, `parts_sim`, `parts_circuit`, `parts_board` |
| Manufacturing | `parts_cnc`, `parts_unfold`, `parts_cam`, `parts_mold`, `parts_scan_diff`, `parts_factory` |

### The 34 proof codes

Use the [typed registry](../crates/parts-proof/src/lib.rs) for spelling.
Retain severity and measured limits. For example, a choked throat is expected
in the de Laval benchmark. Raw solver messages can carry additional tags
such as `#DRYOUT!` or `#FLOW!` outside this registry.

| Inspect | Codes |
| --- | --- |
| Inputs, topology and provenance | `#UNIT!`, `#REF!`, `#SOLID!`, `#CAL!`, `#STALE!`, `#APPROX!`, `#SKETCH!` |
| Fit, assembly and print | `#FIT!`, `#CLASH!`, `#WALL!`, `#OVERHANG!`, `#RETAIN!` |
| Process and inspection | `#GOUGE!`, `#CLAMP!`, `#CHATTER!`, `#METROLOGY!`, `#DRAFT!` |
| Wiring, sensing and power | `#BEND!`, `#CREEPAGE!`, `#AMPACITY!`, `#RF_BLOCKED!`, `#FOV_CLIP!` |
| Emission, matching and impact | `#EMI_LEAK!`, `#VSWR!`, `#SHATTER!` |
| Seal, cells and flow | `#IP_LEAK!`, `#RUNAWAY!`, `#SWELL!`, `#CHOKED!`, `#SHOCK!` |
| Service life and preview | `#FATIGUE_LIFE!`, `#DELAM!`, `#MOISTURE!`, `#SURROGATE_OOD!` |

## Numerical verification

The measurements below come from the eight CPU integration suites. Run
them with output enabled to distinguish observed values from test limits.

```sh
CARGO_INCREMENTAL=0 cargo test --locked -p parts-sim \
  --test em_fdtd_oracle --test mpm_sph_oracle --test multiphase_oracle \
  --test battery_oracle --test iga_oracle --test compressible_oracle \
  --test durability_oracle --test surrogate_oracle -- --nocapture
```

### P12.1 · Maxwell FDTD

The [Yee grid](../crates/parts-sim/src/em_fdtd/yee.rs) staggers electric
edges and magnetic faces by half a time step. In SI units,

```math
\mu_0\partial_t H=-\nabla\times E,\qquad
\epsilon\partial_t E=\nabla\times H-\sigma E-J_s,\qquad
\Delta t=\frac{S}{c\sqrt{\Delta x^{-2}+\Delta y^{-2}+\Delta z^{-2}}}.
```

Conductivity uses the midpoint electric field. Perfect conductors zero
tangential E. Open boundaries use convolutional perfectly matched layers
(CPML). A gap source gives impedance and reflection coefficient
$\Gamma=(Z-Z_0)/(Z+Z_0)$. The near-to-far transform samples one frequency.
Specify the feed and check voxel resolution before interpreting seam leakage.

The [EM oracle](../crates/parts-sim/tests/em_fdtd_oracle.rs) measured
TE101 at 1.467286 GHz against 1.472150 GHz analytically. Late CPML response
was −58.88 dB relative to the closed cavity. At 900 MHz the bridged 0.05 mm
slot gave 17.45 dBµV/m at 3 m and the open 10 mm slot gave 78.75 dBµV/m.
Both aperture and contact changed.

### P12.2 · MLS-MPM and SPH

[Moving least squares MPM](../crates/parts-sim/src/mpm_sph/mpm.rs)
transfers mass and affine momentum to a quadratic background grid.
For grid spacing $h$, physical offset $r_{ip}=x_i-x_p$ and reference
particle volume $V_p$, the transfer and deformation update are

```math
m_i=\sum_p w_{ip}m_p,\quad
(mv)_i=\sum_p w_{ip}\left[m_p v_p+
\left(m_p C_p-4\Delta t V_p P_p F_p^T/h^2\right)r_{ip}\right],\quad
F_p^{n+1}=(I+\Delta t C_p^{n+1})F_p^n.
```

Undamaged neo-Hookean stress obeys $PF^T=\mu(FF^T-I)+\lambda\ln(\det F)I$.
Other branches implement Ogden elasticity and Drucker–Prager plasticity.
Irreversible damage scales tensile principal stresses by $(1-d)^2$.
The [liquid solver](../crates/parts-sim/src/mpm_sph/sph.rs) uses symmetric
particle pairs, $\rho_i=\sum_j m_jW_{ij}$ and the Tait predictor
$p_i=\rho_0 c^2\max[(\rho_i/\rho_0)^7-1,0]/7$. Optional Jacobi passes
correct density rate and predicted compression.

In the [particle oracle](../crates/parts-sim/tests/mpm_sph_oracle.rs),
20°, 32° and 40° friction produced slopes of 15.64°, 24.24° and 28.05°.
The 160-particle dam-break front advanced at 1.6710 m/s against the
fixture reference $\sqrt{2gH}=1.7718$ m/s. Damage flags count particles.
They do not resolve individual crack surfaces.

### P12.3 · Multiphase flow, cold plates and IP67/IP68

[Shan–Chen](../crates/parts-sim/src/multiphase/shan_chen.rs) uses
$\psi=\rho_0(1-e^{-\rho/\rho_0})$ and fluid interaction
$F=-G\psi(x)\sum_i w_i\psi(x+c_i)c_i$ in lattice units.
The separate [volume fraction solver](../crates/parts-sim/src/multiphase/vof.rs)
advects $\partial_t\alpha+\nabla\cdot(\alpha u)=0$ and evaluates
$F_\sigma=-\sigma\nabla\cdot(\nabla\alpha/|\nabla\alpha|)\nabla\alpha$
where the gradient is resolved. The [Lee source](../crates/parts-sim/src/multiphase/phase_change.rs)
is $\dot m=C_i\alpha_i\rho_i(T-T_{sat})/T_{sat}$ with liquid properties
above saturation and vapour properties below it.

For the [seal](../crates/parts-sim/src/multiphase/ip_seal.rs), let $h_0$
be free height, $g_0$ the installed gap, $L$ the equal bolt spacing,
$b$ the loaded width and $I$ the flange section moment. Use consistent
pressure and length units.

```math
p_w=\rho(gd+v^2/2),\quad
p_{req}=1.5[p_w+\max(0,2\sigma\cos\theta/\delta)],\quad
e_{min}=1-\frac{g_0+5p_w bL^4/(384EI)}{h_0}.
```

For positive squeeze the flat gasket gives
$p_c=E_g[(1-e_{min})^{-2}-(1-e_{min})]/3$.
The ring law gives $p_c=E_g(1.25e_{min}^{1.5}+50e_{min}^6)$.
Loss of contact or $p_c<p_{req}$ triggers `#IP_LEAK!`. The IP67
scenario uses 1 m. IP68 takes a specified depth.

The [multiphase oracle](../crates/parts-sim/tests/multiphase_oracle.rs)
at 3 m and 10% squeeze opened a 0.09727 mm gap with six bolts on a 240 mm
perimeter. Seven still leaked and eight held. At 150 W the single-phase and
boiling cases gave 0.31916 and 0.05171 K/W respectively. The boiling
correlation assumes water on polished copper. The scene adapter projects
a prescribed +X flow path. It does not solve the module's U channel.

### P12.4 · Lithium-ion discharge, runaway and swelling

[Discharge](../crates/parts-sim/src/battery/electrochem.rs) takes positive
current out of a cell. For capacity $Q$ in Ah, state of charge $z$ and
spherical electrode concentration $c$, the reduced transport and symmetric
Butler–Volmer laws are

```math
\dot z=-I/(3600Q),\qquad
\partial_t c=\frac{D}{r^2}\partial_r(r^2\partial_r c),\qquad
\eta_i=\frac{2RT}{F}\operatorname{asinh}\frac{I}{2I_{0,i}}.
```

The voltage uses surface stoichiometries, two RC branches and electrolyte
polarization. The Bernardi balance uses bulk open-circuit voltage $U$ and
absolute temperature in the reversible term.

```math
V=U_{surf}-IR_0-v_1-v_2-\eta_n-\eta_p-\eta_e,\qquad
mc_p\dot T=I(U-V)-IT\partial_T U-G(T-T_a).
```

[Propagation](../crates/parts-sim/src/battery/runaway.rs) replaces the
service load with a charged-cell abuse scenario. Each active reaction has
$\dot\alpha_i=(1-\alpha_i)f_i A_i\exp[-E_i/(RT)]$ with stage exposure
$f_i$. Self-heating of 1 K/s marks onset. Face-connected thermal masses
exchange heat through the barrier. Bottom cells couple to a fixed plate.
[Swelling](../crates/parts-sim/src/battery/swelling.rs) solves the closure
$\max(0,\Delta L-g)=2w+Lp/E_{stack}+t_f\min(p/E_f,\epsilon_{max})$
for two clamped walls, stack compression and a strain-limited foam pad.

In the [battery oracle](../crates/parts-sim/tests/battery_oracle.rs),
5 and 15 A delivered 17.3131 and 16.1272 Wh. The 2 °C/min oven gave
151.65 °C onset for NMC-811 and 208.30 °C for LFP. In the **four-cell row**
a 0.5 mm air gap propagated at 166.5 s. With 3 mm aerogel the hottest
neighbour reached 69.50 °C over 900 s. The separate four-pouch stack grew
2.88 mm and exceeded its 0.5 mm gap by 2.38 mm.

For the **eight-cell sample**, pass `FirewallSpec { grid: [4, 2, 1],
thickness_mm, ..Default::default() }` to `simulate_propagation` with
`CellChemistry::Nmc811Cyl21700`. Trigger cell 0 at 180 °C, ambient 25 °C,
plate coupling 0.04 W/K per cell and a 900 s window gave the following
separate runs.

| Aerogel thickness | Hottest untriggered cell | Secondary onset within 900 s |
| --- | --- | --- |
| 1 mm | 110.17 °C | None |
| 3 mm | 67.30 °C | None |
| 5 mm | 52.98 °C | None |

The network treats each link as a homogeneous barrier. It omits residual
air gaps, vent jets, flames, busbar conduction and barrier degradation.
The vertex map interpolates over the assembly bounds. The solver needs the
grid explicitly because eight cells alone do not specify the arrangement.

### P12.5 · Exact NURBS isogeometric analysis

The [IGA solver](../crates/parts-sim/src/iga/solver.rs) uses the same
rational basis for geometry and displacement. For tensor-product B-splines
$N_A$, weights $w_A$, control points $P_A$ and control displacements $d_A$,

```math
R_A=\frac{w_A N_A}{\sum_B w_B N_B},\quad
x=\sum_A R_A P_A,\quad u=\sum_A R_A d_A,\quad
K_{AB}=\int_\Omega B_A^T D B_B\,d\Omega,\quad Kd=f.
```

At fixed loads and supports the [compliance derivative](../crates/parts-sim/src/iga/shape_grad.rs)
is $-d^T(\partial K/\partial P_A)d$. Moving loads add
$2d^T\partial f/\partial P_A$. Exact geometry still requires numerical
integration, adequate spans and appropriate supports. The
[scene adapter](../crates/parts-sim/src/iga/scene.rs) constructs a local
plate or bend and flags its projection with `#APPROX!`.

The [IGA oracle](../crates/parts-sim/tests/iga_oracle.rs) preserved a
quarter circle to 5.33 × 10⁻¹⁵ mm. Kirsch concentration fell from 3.05026
at 8 spans to 3.01508 at 24 against the infinite-plate value 3. The worst
relative compliance gradient discrepancy was 9.924 × 10⁻⁷.

### P12.6 · Compressible DG and HLLC

The [quasi-1D solver](../crates/parts-sim/src/compressible/dg_1d.rs)
uses P1 or P2 Legendre–Gauss–Lobatto discontinuous Galerkin elements. For
area $A$, velocity $u$ and total energy density $E$,

```math
\partial_t\left(A\begin{bmatrix}\rho\\\rho u\\E\end{bmatrix}\right)
+\partial_x\left(A\begin{bmatrix}\rho u\\\rho u^2+p\\u(E+p)\end{bmatrix}\right)
=\begin{bmatrix}0\\p\,\partial_x A\\0\end{bmatrix},\qquad
p=(\gamma-1)(E-\rho u^2/2).
```

The [HLLC flux](../crates/parts-sim/src/compressible/flux.rs) uses
$F_k^*=F_k+S_k(U_k^*-U_k)$ in the selected star region. Inadmissible
star states fall back to HLLE. The [planar solver](../crates/parts-sim/src/compressible/flow_2d.rs)
uses body-fitted finite volumes with optional Spalart–Allmaras transport.
Supply the flow domain and boundary conditions separately from the CAD.

The [flow oracle](../crates/parts-sim/tests/compressible_oracle.rs) measured
Sod relative L1 errors of 0.701%, 1.523% and 0.551% for density, velocity
and pressure at $t=0.2$ on 240 P1 elements. With area ratio 2 the de Laval
exit reached Mach 2.19687 against 2.19720. The
[aerospike](../samples/frontiers/aerospike-thruster.parts) projection
reported 5,898.91 N and 249.38 s specific impulse for its prescribed domain.

### P12.7 · Ten-year durability

[Paris–Walker growth](../crates/parts-sim/src/durability/paris.rs) uses
$K_{max}=Y(a/W)\sigma_{max}\sqrt{\pi a}$ and
$da/dN=C[K_{max}(1-R)^{\gamma_W}]^m$ above threshold. Instability uses
$K_{max}=K_{Ic}$ or exhaustion of the ligament. Divide cycles by the
specified annual count to obtain years.

[Classical laminate theory](../crates/parts-sim/src/durability/composites.rs)
solves the coupled membrane and bending system. The
[moisture model](../crates/parts-sim/src/durability/moisture.rs) assumes
constant exposure with Arrhenius diffusivity, using kelvin.

```math
\begin{bmatrix}N\\M\end{bmatrix}=
\begin{bmatrix}A&B\\B&D\end{bmatrix}
\begin{bmatrix}\epsilon_0\\\kappa\end{bmatrix},\qquad
\partial_t c=D_m\nabla^2 c,\quad
D_m=D_{23}\exp[(E_a/R_g)(1/296.15-1/T)].
```

The [durability oracle](../crates/parts-sim/tests/durability_oracle.rs)
predicted 40,531,594.585 cycles against 40,531,594.561 analytically
for $Y=1.12$, $R=0$ and $m=3.2$. The symmetric carbon laminate reached
first-ply load factors 2.12278 (Tsai–Wu) and 2.29599 (Hashin). At Fourier
number 0.05, normalized PA6 uptake was 0.504088 by series and 0.504078
by Crank–Nicolson. These are independent scenarios. A ten-year horizon
requires a representative duty cycle, flaw population and environment.

### P12.8 · Pure-Rust FNO and DeepONet

The [Fourier neural operator](../crates/parts-sim/src/surrogate/fno.rs)
uses periodic grids. With lifted features $v$, skip map $W$, retained
spectral weights $R_k$ and output projection $Q$, its layer evaluates

```math
y=Q\,\mathrm{GELU}\left(Wv+\mathcal F^{-1}[R_k\mathcal F(v)_k]\right).
```

For irregular vertices the [document path](../crates/parts-sim/src/surrogate/distill.rs)
trains three [DeepONets](../crates/parts-sim/src/surrogate/deeponet.rs).
Each predicts a normalized field
$\hat s(p,x)=\operatorname{clip}_{[0,1]}(b+\sum_j B_j(p)T_j(x))$ and
five scalar outputs. Split conformal bands use the ordered residual at
rank $\lceil0.9(n+1)\rceil$. Coverage is marginal before abstention.

Missing or out-of-range parameters, invalid query coordinates or excessive
ensemble spread trigger `#SURROGATE_OOD!`. Discard the preview and run
the underlying solver when `requires_exact_verify` is set. The prediction
API returns absent scalars and an empty field on abstention. Rebuild cached
models after changes to geometry, dependencies, material or loads.

The [surrogate oracle](../crates/parts-sim/tests/surrogate_oracle.rs) gave
relative L2 error 0.020952 for periodic Poisson. On 32 bearing validation
designs the XY safety factor error was 0.148% and mass error 1.103%.
The field error was **52.63% on four designs**. Scalar accuracy gives no
assurance about local stress peaks. The warmed median for 256 vertices
was 169 µs in this run. Timing depends on the machine and build.

## Qualification boundary

Use these checks to choose what to measure. A closed mesh says nothing
about fluid tightness. The section omits a housing wall, return collectors,
full wiring and thread detail. The board contains representative pads and
component envelopes. Do not fabricate or energize it from this fixture.

Validate the complete assembly with measured cell, seal and coolant data,
instrumented abuse and ingress tests, calibrated emissions measurements and
the applicable structural and environmental test programme. These runs
provide no UL listing, FCC compliance determination, IP qualification or
FAA approval.
