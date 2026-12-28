# 10 — Multi-Physics Roadmap & How `parts` Supersedes Incumbents (`v2.0` / `M5`)

## 1. The Structural Moat: Why Incumbents Cannot Follow Easily

Today's mechanical engineering toolchain is split across **five disconnected silos** built between the 1990s and 2010s:

| Silo | Incumbents | Structural Blind Spot |
|---|---|---|
| **CAD Geometry** | SolidWorks, Fusion 360, Onshape, FreeCAD | Loses topological face names across edits; no native unit/fit/calibration currency; GUI-first, hostile to coding agents and Git CI. |
| **Structural / Thermal / CFD** | Ansys, SimScale, SolidWorks Simulation | Treats 3D prints as isotropic injection-molded blocks; body-fitted tetrahedral meshing fails on real CAD; `$5k–$50k/seat` or cloud credits; zero agent gradient API. |
| **Generative / Topology** | nTop, Fusion Generative | Cloud-locked or `$10k+/yr`; outputs uneditable triangle soup that violates real print overhangs or 3-axis CNC access. |
| **Mechanisms & Robotics** | MuJoCo, Bullet, Fusion Motion | Approximates exact B-rep cylinders, involute teeth, and threads with coarse convex hulls; ignores calibrated printer clearance and ISO 286 tolerances. |
| **Slicing & Manufacturing** | OrcaSlicer, PrusaSlicer, Bambu Studio | Consumes triangle-soup STLs with zero knowledge of load paths, stress hotspots, or semantic protected faces (`housing.front`). |

**`parts` collapses all five silos into one pure-Rust binary** sharing:
1. One exact analytic + trimmed-NURBS B-rep with persistent semantic face names (`cam.hook`, `housing.seat`),
2. One `wgpu` GPU compute/render device shared between `parts-view` and `parts-sim` (100k–1M+ elements in `< 1 s` with zero CPU mesh copies),
3. One direct B-rep slicer (`parts-fab`) that knows every bead tangent, seam, gyroid wall, and build orientation,
4. One calibrated physical metrology & spool-strength model (`parts.lock`),
5. One agent-native CLI + JSON + differentiable gradient loop (`parts check`, `parts try --gradients --json`, `parts optimize`) enforced in Bowerbird CI.

---

## 2. Five-Tier Multi-Physics Capability Map

### Tier 1 — Manufacturing-Native Solid Mechanics *(Highest Immediate Moat)*

1. **Toolpath-Exact Anisotropic FEA (`parts-fab` → `parts-sim` coupling)**
   - Every H8/H20 voxel reads the *exact local extruded road tangent*, perimeter count, gyroid wall density, bridge span, and Z-seam / scarf weld coordinates straight from `parts-fab`.
   - Predicts seam-initiation fractures, perimeter-to-infill delamination, and corner-reversal weak spots before slicing finishes—something no standalone CAD or FEA suite can model.
2. **Closed-Loop Spool Strength Calibration (`parts calibrate --strength`)**
   - Generates a fast (~10 min) snap-off 3-point bend coupon printed both flat (XY) and upright (Z).
   - User breaks both coupons on a €10 luggage/kitchen scale and runs `parts calibrate strength --xy-n 64 --z-n 28`.
   - Fits *that exact spool and nozzle temperature's* real `E_xy`, `σ_xy`, and `σ_z` into `parts.lock`, replacing generic datasheet estimates (which vary 2–3× across filament brands) with measured physical truth.
3. **Print Thermal Warpage & Inverse Pre-Warp Compensation**
   - Layer-by-layer cooling shrinkage (`ABS`, `ASA`, `PC`, `PA-CF`, `PETG`) vs. bed adhesion peel stress.
   - Predicts corner lift and dimensional bow (`#WARP!` warning / `must keep warp below 0.25 mm`), auto-places mouse ears/brims, and can optionally **inverse-warp the toolpath/B-rep** so the cooled part lands dead flat.
4. **Creep, Thermal Softening (`Tg`) & Cyclic Fatigue**
   - Time–temperature superposition (Findley/Norton creep + glass-transition softening: *"Will this PLA clip sag in a 65 °C parked car under 15 N?"*), Nylon moisture swelling, and S-N cyclic fatigue life (`must survive 50_000 cycles at 12 N`).

### Tier 2 — Nonlinear Mechanics, Snap-Fits & Bolted Contact

5. **Nonlinear Large-Deformation, Hyperelasticity & Buckling**
   - Total-Lagrangian geometric nonlinearity + Neo-Hookean / Mooney–Rivlin hyperelasticity (TPU gaskets, O-rings, living hinges) + J2 elastoplastic yielding (ductile aluminum/steel brackets).
   - Arc-length (Riks) snap-fit & thin-wall buckling solver predicting exact insertion force, pull-out force, permanent plastic set, and snap-through collapse.
6. **Multi-Body Contact Mechanics & Bolt Preload**
   - Penalty / Augmented-Lagrangian frictional contact between mating parts, bearings, shafts, and bolted flanges.
   - Models M2–M12 fastener torque → axial preload → gasket compression pressure → flange separation load (catches leaking enclosures and slipping brackets).

### Tier 3 — Exact Mechanisms, Dynamics, Impact & Tolerance Physics

7. **Exact Analytic B-Rep Contact Dynamics**
   - Uses exact analytic cylinders, involute gear profiles, helical threads, and planes rather than convex-hull proxies.
   - Simulates bore-shaft clearance rattle, involute tooth flank contact + backlash + mesh friction, Hertzian contact stress, and leadscrew self-locking (`μ > tan(lead_angle)`).
8. **Actuators, Springs & Drivetrains**
   - First-class declarative hardware dynamics: stepper/BLDC/servo torque–speed curves and stall current, compression/torsion/leaf springs, belt/pulley tension, planetary/cycloidal/worm gear efficiency and backdrivability.
9. **Explicit Impact & Drop-Test Dynamics**
   - Explicit central-difference elastoplastic impact solver on `wgpu`: `must survive drop 1.5 m onto concrete` tests all 6 faces + 8 corners and identifies which enclosure boss or clip fractures first.
10. **Monte Carlo Tolerance-Stackup Physics**
    - Samples 1,000 perturbed assemblies from calibrated printer bore sigma + ISO 286 metal tolerances + operating thermal expansion (`-10..60 °C`) → outputs **statistical assembly yield** (`99.6% assemble without binding; 99th-percentile lash 0.14 mm`).

### Tier 4 — GPU Fluid Dynamics (`wgpu` LBM), Electronics Cooling & Magnetics

11. **Real-Time `wgpu` Lattice-Boltzmann CFD (D3Q19 / D3Q27)**
    - Runs straight on our voxelized B-rep inside **`wgpu` compute shaders** with zero body-fitted tet meshing.
    - Interactive airflow streamlines, fan-duct pressure drop (`Pa` vs. `CFM`), heatsink fin optimization, drone duct drag & prop-wash, cyclone/vacuum separators, and fluid manifolds directly inside the `Try It` viewport.
12. **Conjugate Heat Transfer (CHT) — Electronics Cooling**
    - Declarative heat sources and cooling hardware (`heat 15 W on pcb.soc`, `fan 4010 on housing.intake`) coupled across solid conduction (Al/Cu/PETG/thermal pads), radiation, and LBM airflow convection.
    - Enforces `must keep pcb.soc below 80 C at 25 C ambient` and guards plastic enclosures against `Tg` softening (`must keep housing.wall below 55 C`).
13. **3D Magnetostatics (FEMM-Class)**
    - Pure-Rust magnetic scalar/vector potential solver for `N35`–`N52` neodymium magnets, ferromagnetic keepers, Hall-effect sensor air-gaps, magnetic lid latches, MagSafe couplings, and motor detent torque.

### Tier 5 — Vibration, Acoustics & The Checkmate: Differentiable Inverse Design

14. **Modal & Eigenvalue Analysis (`f1..f10`) on GPU**
    - Matrix-free Lanczos / LOBPCG eigensolver reusing our existing H8 stiffness & mass operators.
    - Animated mode shapes in `Try It`; essential for drone frames (avoiding motor/prop harmonics), CNC gantries (chatter stiffness), and 3D printer toolheads (predicting Klipper Input Shaper resonance frequency before printing!).
15. **Harmonic & Random Vibration (PSD) + Acoustics (Helmholtz / FDTD)**
    - Bike/automotive/UAV vibration fatigue sweeps (`5 G RMS, 10–500 Hz`), plus acoustic port/muffler/speaker enclosure resonance modeling.
16. **Adjoint Physics Gradients for Coding Agents (`parts try --gradients --json`)**
    - Computes exact parametric sensitivities (`∂SF/∂wall`, `∂SF/∂rib_h`, `∂mass/∂fillet_r`, `∂T_max/∂vent_area`) in one adjoint solve and emits them as JSON.
    - Coding agents stop guessing blindly over 20 retries and converge to Pareto-optimal engineering designs in 2 edits. *No incumbent offers an agent-readable differentiable physics CLI.*
17. **Manufacturing-Aware Topology & Lattice Optimization (`parts optimize`)**
    - Adjoint SIMP / level-set optimization on `wgpu` enforcing `<= 45°` print overhangs (or 3-axis CNC accessibility!) and anisotropic Z-layer strength simultaneously—exporting clean parametric ribs, graded infill density fields, or exact trimmed NURBS/B-rep surfaces instead of unusable triangle soup.

---

## 3. Declarative `.parts` Multi-Physics DSL Extensions

Every Tier 1–5 engine plugs cleanly into the existing `.parts` syntax (`<2k` token budget preserved via concise verbs):

```parts
# Loads, thermal sources, actuators & magnets
heat 12 W on pcb.soc
fan 4010 on housing.intake, flow: 6.5 cfm
magnet "N52 6x3" in lid.pocket
motor "NEMA17-42mm" on drive.shaft, torque: 0.45 N*m

# Declarative multi-physics CI proofs
must hold 40 N on cam.hook, safety_factor: 2.0, nonlinear: true
must keep warp below 0.25 mm
must keep pcb.soc below 75 C at 25 C ambient
must keep housing.wall below 55 C
must resonate above 180 Hz
must survive drop 1.5 m onto concrete
must pull 4.5 N on lid.magnet at 1.2 mm gap
must assemble 99.5% across calibrated tolerances
```

New CLI surfaces (every button in `Try It` maps 1:1 to CLI):
- `parts calibrate strength --printer <id> --material <mat> --xy-n <F> --z-n <F>`
- `parts try <file> --fea --toolpath-exact --nonlinear --gradients --json`
- `parts try <file> --thermal --cfd --modal --drop 1.5m --montecarlo 1000 --json`
- `parts optimize <file> --target mass --min-sf 2.0 --overhang 45deg --format parts|infill-field`

---

## 4. Shared `wgpu` GPU Compute Architecture

`parts-view` already owns a `wgpu::Device` shared with Rune via `Gpu::try_from_wgpu` / `App::with_gpu`. In `v2.0`, `parts-sim` runs matrix-free compute passes on the **same `wgpu::Device`** (with a clean pure-Rust CPU fallback for headless CI without Vulkan):

- **Shared Voxel Buffer (`u32` material/orientation + `f32` stress/temp/velocity fields):** Zero-copy transfer from `parts-sim` compute shaders directly into `parts-view` fragment shaders for live 60 fps stress, temperature, mode-shape, and LBM streamline rendering.
- **Scale Target:** `250k–1M` H8 voxels or LBM lattice cells in `< 1 s` on integrated ThinkPad GPUs (`RADV` / `ANV` / Apple Metal / DX12), keeping `parts` 100% local with zero cloud wait times.

---

## 5. Automated CI Oracles (Keeping Every Physics Engine Honest)

No physics engine ships without a deterministic oracle in `tests/oracles/`:

| Engine | Automated CI Oracle | Pass Criterion |
|---|---|---|
| **Toolpath-exact FEA & `calibrate --strength`** | Analytical orthotropic laminates + **CalculiX** anisotropic shells + real physical 3-point bend break coupons (XY vs. Z). | `< 5%` vs. CalculiX; directional break prediction matches physical coupons within calibrated σ. |
| **Nonlinear / Hyperelastic / Buckling / Contact** | Analytical Euler column buckling (`P_cr = π²EI / (KL)²`), Hertzian cylinder/sphere contact, and **CalculiX** `*STATIC, NLGEOM` + `*CONTACT PAIR`. | `< 4%` deflection, buckling load, and peak contact pressure. |
| **Print Warpage & Creep** | Analytical bimetallic Timoshenko strip curvature + physical ABS/ASA calibration bridge curl tests. | Correct curl sign & magnitude within `±15%` of measured print curl. |
| **`wgpu` LBM CFD & Conjugate Heat Transfer** | Analytical Poiseuille pipe flow, Blasius flat-plate boundary layer, 1D/2D fin efficiency (`η = tanh(mL)/mL`), and **OpenFOAM** duct benchmark. | `< 3%` Poiseuille pressure drop; `< 5%` junction temperature vs. OpenFOAM/analytical fin. |
| **3D Magnetostatics** | Analytical axial field & pull force of cylindrical dipole (`B(z)`) + **FEMM** axisymmetric magnet-to-steel gap curves. | `< 5%` pull force across `0.2..10 mm` air gaps. |
| **Modal Vibration & Drop Impact** | Analytical cantilever natural frequencies (`f_n = (β_n L)² / (2π L²) √(EI/ρA)`) + **CalculiX** `*FREQUENCY` + conservation of momentum/energy on elastic rebound. | `< 2%` on first 5 natural frequencies; `< 0.1%` energy drift on elastic impact. |
| **Adjoint Gradients & Topology Opt** | Finite-difference verification (`|(∂f/∂p)_adj - (f(p+ε)-f(p-ε))/2ε| < 1e-4`) + compliance reduction verification on MBB beam. | Exact gradient match `< 1e-4`; optimized MBB beam beats baseline compliance at equal mass & satisfies `<= 45°` overhang. |

---

## 6. Linear Milestone Plan (`M5 · v2.0 Multi-Physics & Inverse Design`)

Tracked in Linear under project **[parts](https://linear.app/ginger-media/project/parts-c18e480d4824)**, parent epic **`GIN-5845`** (blocked by `M4 · v1.0` `GIN-5822`):

| Issue | Focus | Priority | Estimate | Depends On |
|---|---|---|---|---|
| **`GIN-5846`** (`P5.1`) | Toolpath-Exact Anisotropic FEA, `parts calibrate --strength` Spool Calibration & Print Thermal Warpage / Inverse Pre-Warp | High | 8 pt | `GIN-5822` |
| **`GIN-5847`** (`P5.2`) | Nonlinear Large-Deformation FEA (TPU Hyperelasticity, J2 Plasticity, Snap-Fit Buckling) & Bolted Contact Preload | High | 8 pt | `GIN-5822` |
| **`GIN-5848`** (`P5.3`) | Adjoint Physics Gradients (`parts try --gradients --json`) & Manufacturing-Aware Topology/Lattice Optimization (`parts optimize`) | High | 8 pt | `GIN-5846`, `GIN-5847` |
| **`GIN-5849`** (`P5.4`) | `wgpu` Compute D3Q19 Lattice-Boltzmann CFD, Conjugate Heat Transfer (Electronics Cooling) & 3D Magnetostatics | Medium | 8 pt | `GIN-5822` |
| **`GIN-5850`** (`P5.5`) | Analytic B-Rep Contact Dynamics, Actuators/Drivetrains, GPU Modal Vibration (`f1..f10`), Explicit Drop-Test Impact & Monte Carlo Tolerance Physics | Medium | 8 pt | `GIN-5822` |

**Exit Gate (`M5 · v2.0`):** Design, optimize via agent gradients (`--gradients --json`), thermally & structurally verify, inverse-warp, slice, and physically break-test/cool a real **forced-air electronics enclosure + compliant TPU/PETG drone/robot actuator housing** where predicted break load, junction temperature, resonant frequency, and 1.5 m drop survival all hold up physically.
