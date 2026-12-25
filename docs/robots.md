# Robots and simulated ground truth

This page describes the robot presets, the robot file (`crest/robot/v1`), the MATLAB ground-truth generator, and how to define a new robot.
File formats: [Data formats](data_formats.md). Measurements and estimation: [Measurements](measurements.md), [C++ applications](estimation.md).

## Scope

Single-segment tendon-driven continuum robots (TDCRs) with any number of tendons, straight or helical routing, and a solid, hollow, or custom backbone cross section.
Multi-segment robots are out of scope.
The ground truth is a static equilibrium of the subsegment Cosserat-rod model VCref of [[Rao2021]](citing.md#rao2021), with per-disk tendon hole positions; gravity and distributed loads are not modeled.

## Presets

| Robot | Tendons ($\theta_0$, turns) | Load cases | Dataset |
|---|---|---|---|
| C1 `C1_helical` | `0` (1 turn), `2*pi/3` (straight), `4*pi/3` (straight) | 60, sampled once without a seed (`loads.csv`) | `data/sim/C1_helical/` (the simulated data of [[Ticozzi2026]](citing.md#ticozzi2026)) |
| C2 `C2_straight` | `0`, `2*pi/3`, `4*pi/3`, all straight | the first 25 load cases of C1 (run ids 1 to 25); replacements with seed 2 | `data/sim/C2_straight/` |
| C3 `C3_two_helices` | `0` (1 turn), `2*pi/3` (2 turns), `4*pi/3` (straight) | the first 25 load cases of C1 (run ids 1 to 25); replacements with seed 3 | `data/sim/C3_two_helices/` |

C2 and C3 use 25 runs to keep the generation time short; setting `n_runs: 60` in their robot files regenerates them on all 60 C1 load cases.
All three share the C1 backbone and disks: $L = 0.4$ m, 15 disks at $s_k = kL/15$, routing radius 10 mm, solid circular backbone of radius 1 mm, $E = 54$ GPa, $\nu = 0.3$.
Robot files: `configs/robots/`; every dataset holds a copy as `robot.yaml` and a routing plot `routing.png`.

Shared holes. A helix of whole turns on the routing radius of another tendon meets that tendon's angle somewhere.
When this happens at a disk, both tendons pass through the same hole position; `crest.robot.coincidences` lists these cases and the routing plots mark them (circles; crosses for crossings between disks).
The solver treats tendons as independent force lines, so the ground truth is unaffected; a physical robot would need the tendons concerned in one hole.

| Robot | Shared holes |
|---|---|
| C1 | tendons 1 and 2 at disk 5 ($\theta = 2\pi/3$); tendons 1 and 3 at disk 10 ($\theta = 4\pi/3$) |
| C2 | none |
| C3 | tendons 1, 2, 3 at disk 10 ($s = 2L/3$, $\theta = 4\pi/3$); tendons 2 and 3 cross between disks 2 and 3 ($s = L/6$) |

## Robot file (`crest/robot/v1`)

| Key | Content |
|---|---|
| `name`, `description`, `provenance` | Name (letters, digits, `_`, `.`, `-`), text, origin of the parameters |
| `backbone.length` | $L$ (m) |
| `backbone.cross_section` | `{type: circular, outer_radius, inner_radius}` (m; solid for `inner_radius: 0`), or `{type: custom, stiffness: {EI_x, EI_y, GJ, GA_x, GA_y, EA}}` mapped to $K_{bt} = \mathrm{diag}(EI_x, EI_y, GJ)$, $K_{se} = \mathrm{diag}(GA_x, GA_y, EA)$ |
| `backbone.material` | `youngs_modulus` (Pa), `poisson_ratio` (required for `circular`), `density` (kg/m^3, stored, unused) |
| `disks` | `count` $n$ (disks at $s_k = kL/n$, $k = 1..n$), `mass` (kg, stored, unused) |
| `tendons` | list of `{radius (m), theta0, turns}`; hole angle at disk $k$: $\theta_0 + \text{turns} \cdot (k/n) \cdot 2\pi$, base holes at $\theta_0$ |
| `solver` | the fixed options of the solver (25 points per subsegment; `fsolve` function tolerance 1e-4, at most 3500 evaluations; `ode45` tolerances 1e-6 and 1e-3); other values are rejected |
| `gt_generation` | `n_runs` (with `load_cases`: the first `n_runs` cases of the file, at most its length); `load_cases` (a load-case CSV; relative paths are taken next to the robot file, then from the repository root) or `seed` (MATLAB `rng(seed, 'twister')`); `load_case_label` (`input` or `C1_case`); `replacement_seed`; ranges `tendon_tension`, `tip_force` (N), `tip_moment` (Nm; not drawn when min = max); `certification.prefer` (`direct` or `continuation`) |
| `visual` | visual-only rendering parameters ([Blender renders](rendering.md)) |

For a circular cross section the stiffness is $G = E/(2(1+\nu))$, $I = \pi(r_o^4 - r_i^4)/4$, $A = \pi(r_o^2 - r_i^2)$, $K_{bt} = \mathrm{diag}(EI, EI, 2GI)$, $K_{se} = \mathrm{diag}(GA, GA, EA)$.

`theta0` is a string with a restricted arithmetic expression: numbers (`2`, `0.5`, `.5`), `pi`, `+ - * /`, parentheses, unary minus.
Binary operators are evaluated left to right with the usual precedence (`2*pi/3` is $(2\pi)/3$), identically in Python (`crest.robot.eval_angle`) and MATLAB (`crest_eval_angle.m`), so both obtain the same double.
YAML 1.1 reads `54.0e9` as a string; write exponents with a sign (`54.0e+9`).

## Generator (`matlab/gt/`)

| File | Function |
|---|---|
| `crest_tdcr_solve_1seg.m` | Static equilibrium for given tendon tensions and tip load (VCref with per-disk holes, any number of tendons) |
| `crest_solve_certified.m` | Load continuation from the straight rod with a convergence certificate |
| `crest_generate_gt.m` | Batch generation: load cases, certified solves (`parfor`), replacements, atomic write |
| `crest_gt_cli.m` | Entry point: options from the robot JSON |
| `crest_robot_from_json.m`, `crest_eval_angle.m` | Robot parameters from the JSON written by Python |
| `crest_write_gt_batch.m`, `crest_read_gt_batch.m` | Format (a) |

Certification (from `crest_solve_certified.m`): every continuation step satisfies the disk equilibria to $\max|r| \le 10^{-6}$; no node moves more than 0.01 m between steps; the sign of $\det J$ never changes and no interior minimum of the smallest singular value of $J$ approaches zero; a direct solve from the straight rod at full load lands on the same shape (with `prefer: direct` the direct-solve shape is returned whenever it converges, and a different direct-solve equilibrium with the same $\mathrm{sign}(\det J)$ is accepted and flagged bistable).
A load case that fails certification is replaced by fresh draws from the ranges of the robot file, in run-id order, at most five per case; if a case gets no certified replacement, nothing is written.

Outputs of a generation: `gt.bin` (format a), `certificate.csv` (format g), `loads.csv` (format h with a `source` column: `input`, `C1_case`, `sampled`, or `replacement`), `robot.json`, `generation.json` (MATLAB version, options, timing, replacements).
`crest.gt.package` turns them into a dataset folder with `manifest.yaml`, `README.md`, and `routing.png`.

Requirements: MATLAB with `readmatrix`, `jsondecode`, `writetable`, and `-batch` (R2019a or later; developed for R2024b, the release on the development Mac), the Optimization Toolbox (`fsolve`); the Parallel Computing Toolbox is optional (`parfor` runs serially without it). GNU Octave is not supported.

## Defining a new robot

The example `configs/robots/examples/T4_hollow_half_turn.yaml` follows these steps; `tools/gt_tool.py pipeline` runs all of them for it (MATLAB required).

1. **Write the robot file.** Copy a preset, give it a new `name`, and set the backbone, disks, and tendons. For a new dataset, give `gt_generation` a `seed` and the load ranges (or a `load_cases` file).

   ```yaml
   schema: crest/robot/v1
   name: T4_hollow_half_turn
   backbone:
     length: 0.3
     cross_section: {type: circular, outer_radius: 1.2e-3, inner_radius: 0.8e-3}
     material: {youngs_modulus: 54.0e+9, poisson_ratio: 0.3, density: 6450}
   disks: {count: 12, mass: 3.0e-3}
   tendons:
     - {radius: 8.0e-3, theta0: "pi/4",   turns: 0.5}
     - {radius: 8.0e-3, theta0: "3*pi/4", turns: 0}
     - {radius: 8.0e-3, theta0: "5*pi/4", turns: 0}
     - {radius: 8.0e-3, theta0: "7*pi/4", turns: 0}
   gt_generation:
     n_runs: 5
     seed: 11
     tendon_tension: {min: 0.0, max: 10.0}
     tip_force: {min: -0.5, max: 0.5}
   ```

2. **Check the routing.** `tools/gt_tool.py plot` draws the undeformed robot and marks shared holes; in the example, tendon 1 meets tendon 2 at disk 6 and tendon 3 at disk 12.

   <!-- docs-test: run -->
   ```bash
   python tools/gt_tool.py plot configs/robots/examples/T4_hollow_half_turn.yaml routing.png
   ```

3. **Generate the ground truth** (MATLAB):

   <!-- docs-test: run needs=matlab -->
   ```bash
   python tools/gt_tool.py generate configs/robots/examples/T4_hollow_half_turn.yaml --out OUT --work WORK --log gen.log --n-runs 2
   ```

   The command writes the robot JSON into `WORK`, runs `crest_gt_cli` with `matlab -batch`, and logs to `gen.log`; the output folder `OUT` must not exist.
   The terminal shows one line per finished solve, for example `crest_generate_gt: [ 7/25] run 7 certified; returned direct, 10 steps in 83.2 s; elapsed 05:12, remaining about 13:20` (with `parfor` the remaining time is a rough estimate); `--n-runs N` overrides `n_runs`.

4. **Inspect the certificate.** The report at the end of `gen.log` and `OUT/certificate.csv` list, per run, the continuation steps, the final residual, sign changes, singular-value dips, the direct-solve check, the returned equilibrium, and bistability; `OUT/generation.json` lists the replacements.

5. **Package the dataset:**

   <!-- docs-test: run needs=matlab -->
   ```bash
   python tools/gt_tool.py package OUT configs/robots/examples/T4_hollow_half_turn.yaml my_datasets/T4_hollow_half_turn
   ```

   This writes `manifest.yaml`, `README.md`, and `routing.png`, and checks the folder with `crest.datasets.verify`; `crest.datasets` then finds the dataset by name.

6. **Run a scenario.** Synthesize measurements (use portable random number generation for new data, [Measurements](measurements.md)) and estimate, for example with five positions and the proposed method, with a run file that names the dataset folder; `crest gt generate ROBOT.yaml --dataset DIR` combines steps 3 and 5.
   Two rules follow from the estimators. Measurements are taken at GT samples (nearest sample within 1e-4 m, else the synthesis stops with `GT lookup failed`); the samples are 24 per subsegment, so the disks are samples for every robot, while the S1 to S3 fractions of $L$ are samples only when the disk count is a multiple of 5 (C1 to C3). The estimators move a measurement to the nearest estimation node (with a warning), so sensors should lie on nodes. For the example (12 disks), `tools/gt_tool.py pipeline` moves the S3 sensors to the nearest disks (2, 5, 7, 10, 12) and estimates on 13 nodes, one per disk and the base.

## References

[Ticozzi2026], [Rao2021]: [Citing and references](citing.md).
