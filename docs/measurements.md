# Measurements: synthesis, reproducibility, and node association

This page describes how `crest` produces measurement sets and how the two estimators attach measurements to their nodes.
The file formats are in [Data formats](data_formats.md#measurement-sets-crestmeasurementsv1-json); the measurement models follow [[Ticozzi2026]](citing.md#ticozzi2026), Sec. IV-A, for simulated data and Sec. V-B for the experimental data of [[Dash2026]](citing.md#dash2026).

## Pipeline

A scenario (`configs/scenarios/*.yaml`, schema `crest/scenario/v1`) and a dataset resolve to a synthesis request (`crest/synthesis/v1`, JSON; `crest.synthesis.request_from_scenario`).
`crest_synthesize REQUEST.json -o SET.json` writes the measurement set (`crest/measurements/v1`).
The estimators read the set, never the scenario, so a set fixes the measurements of every run on every platform.

<!-- docs-test: usage -->
```bash
crest_synthesize REQUEST.json -o SET.json [--check proposed|baseline]...
crest_synthesize --detect-paper-position-order
crest_synthesize --build-info
crest_validate SET.json --method proposed|baseline [--nodes N] [--divisions D]
```

## Synthesis request (`crest/synthesis/v1`)

| Key | Content |
|---|---|
| `scenario` | Name written to the set |
| `data` | `mode` (`simulated`, format (a); `experimental`, format (d)), `name`, `path` (relative to the working directory), `sha256` (recorded in the set; `crest.datasets.verify` checks the file), `runs` (list of run ids, or `null` for all) |
| `nodes` | Estimation nodes $n$, for the active indices and the validator |
| `sensors` | Simulated: list of `{type: position\|pose\|strain, s: [...], s_unit: fraction\|m}`, in consumption order |
| `active_disks` | Experimental: 0-based disk indices |
| `noise` | `position` (m), `rotation` (rad), `strain` (6 values): sampling standard deviations; experimental: `position` only, for the noise model |
| `variance_inflation` | $v$; noise-model standard deviations are $\sigma\sqrt{v}$ |
| `rng` | `mode` (`paper`, `portable`; `none` for experimental), `seed` (`std::mt19937`), `position_draw_order` (paper mode only) |

Scenarios give the sweep factor $c$ of [Ticozzi2026, Sec. IV-E] as `noise_model.scale`; the request carries the scaled sigmas as the double nearest to the exact decimal product $c\,\sigma$ (for example 0.00025 for $c = 0.25$), which is the literal used by the reference results.

## Simulated data

For every run in file order, every sensor in order, and every arclength in order:

1. $s = f L$ for a fraction $f$, with $L$ the arclength of the run's last GT sample (0.39999999999999997 m for robot C1), or $s$ as given in m. An arclength outside $[0, L]$ is an error.
2. The GT sample nearest to $s$ is taken (`crest::batch::getSampleAt`); there must be one within 1e-4 m.
3. The sample is perturbed:
   - pose: $\tilde T = T\,\mathrm{Exp}(n)$ with $n_i = z_i \sigma_i$, $\sigma = [\sigma_\omega \mathbf{1}_3; \sigma_r \mathbf{1}_3]$ (`gtsam::Pose3::expmap`);
   - strain: $\tilde\xi = \xi + [z_i \sigma_{\xi,i}]$;
   - position: $\tilde p_i = p_i + z_i \sigma_r$.
4. The measurement records the requested arclength $s$, the value, and the noise-model sigmas $\sigma\sqrt{v}$.

The active indices of each run (estimate-file header) are $\lfloor (n-1)\,s/L + 10^{-9} \rfloor$ over its measurements, sorted and without repetitions: S1 `{5, 10}`, S2 `{2, 5, 7, 10}`, S3 `{2, 4, 6, 8, 10}` for $n = 11$.

The noise is drawn in one of two modes, set by `rng.mode` of the scenario: `portable` (the default) gives the same values on every platform up to the rounding of the math library; `paper` reproduces the noise draws of [Ticozzi2026] with the toolchain of the published setup.

### Paper mode

Paper mode draws the noise as in the published results: one `std::mt19937(seed)` for the whole request, and one `std::normal_distribution<double>(0, 1)` constructed per perturbation (`perturbPose`, `perturbVector`, and `perturbPoint3` in `crest/synth/BatchUtils.h`).
`perturbPoint3` draws its three values inside one constructor call, whose argument evaluation order the C++ standard leaves unspecified, so the compiler decides which draw goes to $x$, $y$, and $z$.
`crest_synthesize` draws them in three sequenced statements in the order `position_draw_order` (default `xyz`, the order of the published results).
`crest_synthesize --detect-paper-position-order` reports the order in which `perturbPoint3`, compiled by the same compiler, assigns its draws: `zyx` for GCC 15.3 on Linux x86_64, `xyz` for the clang 19.1.7 of the published setup.

The values of a paper-mode set therefore depend on:
- the C++ standard library (`std::normal_distribution` is implementation-defined; libc++ and libstdc++ give different normals);
- the position draw order;
- for poses, the GTSAM build: `Pose3::expmap` was reimplemented between the GTSAM commit of the published setup (`d48b1fc`) and 4.3.0, and the same noise gives poses that differ in the last bits.

Every set records the build that produced it in its `generator` block (setup, GTSAM version, compiler, standard library, noise algorithm, position draw order).

### Portable mode (portable-v1)

Portable mode replaces `std::normal_distribution`, which is implementation-defined, by a published algorithm:

1. Raw words from `std::mt19937(seed)`, which the C++ standard specifies exactly.
2. Uniforms on $(0, 1)$: two consecutive words $a, b$ give $u = (\lfloor a/2^6 \rfloor\, 2^{26} + \lfloor b/2^6 \rfloor + 0.5)\, 2^{-52}$, the midpoint of one of $2^{52}$ equal cells; every operation is exact in double precision, and $u$ is never 0 or 1.
3. Normals by the Box-Muller transform: two consecutive uniforms give $z_1 = \sqrt{-2\ln u_1}\cos(2\pi u_2)$ and $z_2 = \sqrt{-2\ln u_1}\sin(2\pi u_2)$, with $2\pi$ the double 6.283185307179586; both are used, $z_1$ first.
4. One stream for the whole request, consumed in the order of the simulated synthesis above, with positions drawn $x, y, z$ and poses and strains in their component order.

Steps 1 and 2 are exact on every platform; step 3 depends on the rounding of `log`, `cos`, and `sin` in the platform math library.
The test vectors `cpp/tests/data/portable_rng_v1.json` list the first 1000 normals for seed 42 with the words and uniforms they consume; `crest.synthesis.PortableReference` is an independent Python implementation.
Pose values in portable mode still depend on the GTSAM build.

## Experimental data

The measurements of a run are the triangulated disk positions at `active_disks`, in disk order, without injected noise; $L$ is the arclength of the last disk; the tip direction is never a measurement (it is evaluation ground truth).
For E1 and E2 with 11 nodes, every active disk lies on a node.

## Node association and the validator

Measurements keep their requested arclengths; each estimator attaches them as in the published results:

| Measurement | Proposed method (`runMagnusEstimator`) | Baseline (`runLilgeEstimator`) |
|---|---|---|
| Node grid | Accumulated $\Delta s$ per division, last node of a division at its end (`SoftRobotModel`) | $s_i = i\,\Delta s$, $\Delta s = L/(n-1)$ |
| Pose | Node $\lfloor s/\Delta s + 0.5 \rfloor$ (computed by `crest_estimate`) | Same |
| Position | Nearest node; ties to the lower index | Node `std::round(s / ds)`; ties away from zero; dropped outside the grid |
| Strain | At the exact arclength: $\Phi(s) q + \xi^*$ [Ticozzi2026, Eq. (11)] | Node `std::round(s / ds)`, as a prior on the node strain |

`crest_synthesize --check METHOD` and `crest_validate` print a warning for every position or pose (both methods) and every strain reading (baseline only) farther than 1e-9 m from its node, naming the node of each method.
For S2 with the baseline and $L = 0.4$ m, the strain readings taken at $s = 0.10$ m and $0.30$ m lie exactly between two nodes; the baseline's strain is a state defined only at its nodes, so each reading must be attached to one, and the rounding attaches them to nodes 3 and 8 ($s = 0.12$ m and $0.32$ m), half a node spacing away ([Concepts and conventions](concepts.md#how-measurements-are-attached-to-nodes)).
The proposed method evaluates its continuous strain field at the exact arclengths and is not affected; its check prints no strain warning.
A position exactly between two nodes is attached to different nodes by the two methods (for example $s = 0.05999999999999999$ m: node 1 for the proposed method, node 2 for the baseline).

## Paper measurement sets

`data/paper/measurements/` holds the measurement sets of every entry of the paper: S1, S2, S3, the noise sweep `S1_c<c>`, and `E1_<tag>`, `E2_<tag>` for the experimental groups (`123`, `567`, `91011` are runs 1 to 5, 6 to 10, 11 to 15 of `uiuc_tdcr`; `all` is runs 1 to 20); `index.json` lists them with their SHA-256 and the build that produced them.
The simulated sets were synthesized in paper mode by `crest_synthesize` in the published setup and equal the measurements of the publication ([Reproducing the paper](reproducing.md#measurement-sets)); `data/paper/extra/` holds the sets of the parallel-routing entries.
Synthesizing the presets again on another toolchain gives other simulated values.
