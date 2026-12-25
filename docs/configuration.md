# Configuration reference

User-facing configuration files are YAML; each carries a `schema` key and is validated before use (unknown keys are rejected).
`crest` resolves them into JSON requests for the C++ applications ([C++ applications](estimation.md)).
Lengths are in m, angles in rad, forces in N, and moments in N m unless stated otherwise.
Sources of the defaults: [[Ticozzi2026]](citing.md#ticozzi2026) for the methods and scenarios, the parameter file of robot C1 in tdcr-modeling [[Rao2021]](citing.md#rao2021) for the robots.

YAML is read as YAML 1.1: unquoted `off`, `no`, `yes`, and `on` are booleans, and a float exponent needs a sign (`54.0e+9`; `54.0e9` is read as a string).

## Run files

Schema `crest/run/v1`; examples in `configs/runs/`; `crest wizard` writes one interactively.

| Key | Type | Default | Content |
|---|---|---|---|
| `name` | string | required | Name of the run, written to the outputs |
| `description` | string | none | Free text |
| `data.mode` | `simulated`, `experimental` | required | Must equal the kind of the dataset |
| `data.dataset` | string | required | A registered dataset (`crest datasets list`) or a dataset folder |
| `data.runs` | `all` or list of run ids | `all` | Runs to estimate |
| `scenario` | string | required unless `measurements` is given | A scenario preset or file; must apply to `data.mode` |
| `measurements` | string | none | An existing measurement set; synthesis is skipped |
| `methods` | list of strings | none (`crest run` asks) | Method sets, preset names, or method files ([Methods](methods.md#method-presets)) |
| `output.directory` | string | required | Run folder, relative to the working directory |
| `output.overwrite` | bool | false | Replace an existing run folder (only a previous `crest run` output) |
| `post.plots` | `default`, `none` | `default` | Figures after the run |
| `post.render` | bool | false | Blender render of the first estimated run with every method (skipped with a note without Blender) |

References in a run file are resolved in this order: a path relative to the folder of the run file, a path relative to the repository root, then a preset name (`configs/scenarios/<name>.yaml`, `configs/methods/<name>.yaml`, a registered dataset).

## Scenario files

Schema `crest/scenario/v1`; presets in `configs/scenarios/`.

| Key | Type | Default | Content |
|---|---|---|---|
| `name`, `description` | string | required, none | |
| `applies_to` | `simulated`, `experimental` | required | |
| `sensors` | list | simulated: required | `{type: position \| pose \| strain, s: [...], s_unit: fraction \| m}`; `s_unit` defaults to `fraction` (of $L$). The order of the list is the order in which noise is drawn |
| `noise.position` | float (m) | 0.001 | Sampling standard deviation of positions and pose translations, $\sigma_r$ |
| `noise.rotation` | float (rad) | 0.01 | Sampling standard deviation of pose rotations, $\sigma_\omega$ |
| `noise.strain` | 6 floats | 0.05 each | Sampling standard deviations of $[k; p]$ |
| `noise_model.variance_inflation` | float | 10 | $v$: the noise models use $\sigma\sqrt{v}$ |
| `noise_model.scale` | float | 1 | Factor $c$ on $\sigma_r$ and $\sigma_\omega$ (sampling and noise model), the noise sweep of [Ticozzi2026, Sec. IV-E]; strain sigmas unchanged |
| `noise_model.position` | float (m) | experimental: required | Position noise-model standard deviation before inflation (experimental data have no injected noise) |
| `rng.mode` | `paper`, `portable` | `portable` | Random number generation ([Measurements](measurements.md)) |
| `rng.seed` | integer, 0 to $2^{32} - 1$ | 42 | Seed of `std::mt19937` |
| `rng.position_draw_order` | permutation of `xyz` | `xyz` | Paper mode only: order in which the three draws of a position are assigned to $x, y, z$ |
| `active_disks` | list of integers | experimental: required | 0-based disk indices measured; errors are evaluated at every disk |

Defaults of the noise values and of the inflation: [Ticozzi2026, Secs. IV-A, IV-B], as in [[Lilge2022]](citing.md#lilge2022), Sec. 3.2.3.
The presets S1 to S3 and the paper measurement sets use paper mode with seed 42; scenarios without `rng`, and those written by `crest wizard`, use portable mode, which gives the same measurements on every platform up to the rounding of the math library.

| Preset | Sensors | Paper |
|---|---|---|
| `S1_pose` | poses at $L/2$, $L$ | S1 |
| `S2_strain_pose` | strains at $L/4$, $L/2$, $3L/4$, then a pose at $L$ | S2 |
| `S3_position` | positions at $L/5, 2L/5, 3L/5, 4L/5, L$ | S3 |
| `E1` | disks 2, 4, 6, 8, 10 | E1 |
| `E2` | disks 6, 8, 10 | E2 |

## Method files

Schema `crest/method/v1`; presets in `configs/methods/`.

| Key | Type | Default | Content |
|---|---|---|---|
| `name` | string | required | Folder name of the method's outputs; unique within a run |
| `label`, `description` | string | `name`, none | Legends and tables; `crest methods list` |
| `method` | `proposed`, `baseline` | required | |
| `estimation_nodes` | integer $\ge 2$ | 11 | $n$ nodes, $N = n - 1$ intervals [Ticozzi2026, Sec. IV-B] |
| `proposed.basis` | see [Strain bases](bases.md) | `fem_linear` | |
| `proposed.dofs_per_component` | 6 integers | (6, 6, 6, 6, 6, 6) | Coefficients per component $[k_x, k_y, k_z, p_x, p_y, p_z]$; 0 fixes the component; [Ticozzi2026, Table I] |
| `proposed.basis_parameters` | 6 integers | none | The integers of `SoftRobotModel` instead of `dofs_per_component` (exclusive) |
| `proposed.divisions` | integer $\ge 1$ | 1 | Equal divisions; $n - 1$ must be divisible by it |
| `proposed.strain_prior_sigma` | 6 floats | (3000, 3000, 3000, 30, 30, 30) | Prior standard deviation of the coefficients of each component, $\Sigma_q$ [Ticozzi2026, Sec. IV-B] |
| `proposed.magnus_sigma` | float or 6 floats | $10^{-6}$ | Magnus-factor standard deviations, $\Sigma_M = 10^{-12} I_6$ [Ticozzi2026, Sec. IV-B] |
| `baseline.Qc_diag` | 6 floats | (1000, 1000, 1000, 1, 1, 1) | Power-spectral density, angular entries first ([Methods](methods.md#baseline)) |
| `baseline.relative_error_tol` | float | $10^{-9}$ | Relative error tolerance of the LM pass |
| `query.dense_points_between_nodes` | integer $\ge 0$ | 5 | Interior points per node interval of the experimental dense output (61 samples per run for 11 nodes) |

The LM schedule, the tolerances of the proposed method, and the linear solvers are fixed ([Methods](methods.md#solver)).

## Robot files

Schema `crest/robot/v1`; presets in `configs/robots/`, details and the generator in [Robot configurations](robots.md).

| Key | Type | Default | Content |
|---|---|---|---|
| `name` | string (letters, digits, `_`, `.`, `-`) | required | |
| `description`, `provenance` | string | required | |
| `backbone.length` | float (m) | required | $L$ |
| `backbone.cross_section` | `{type: circular, outer_radius, inner_radius}` or `{type: custom, stiffness}` | required | Circular: `inner_radius` 0 for a solid rod; custom: `{EI_x, EI_y, GJ, GA_x, GA_y, EA}` |
| `backbone.material` | `youngs_modulus` (Pa), `poisson_ratio`, `density` (kg/m^3) | required for `circular`; density 0 | Density is stored and unused (no gravity) |
| `disks.count` | integer $\ge 1$ | required | Disks at $s_k = kL/n$, $k = 1, \dots, n$ |
| `disks.mass` | float (kg) | 0 | Stored, unused |
| `tendons` | list of `{radius, theta0, turns}` | required | Hole angle at disk $k$: $\theta_0 + \text{turns} \cdot (k/n) \cdot 2\pi$; `theta0` is an arithmetic expression in `pi` (string); `turns` defaults to 0 (straight) |
| `solver` | fixed values | 25 points per subsegment; `fsolve` 1e-4, 3500 evaluations; `ode45` 1e-6, 1e-3 | The options of the solver; other values are rejected |
| `gt_generation.n_runs` | integer | 60 | Number of load cases |
| `gt_generation.seed` | integer | none | MATLAB `rng(seed, 'twister')` for sampled load cases |
| `gt_generation.load_cases` | string | none | A load-case CSV instead of sampling |
| `gt_generation.load_case_label` | `input`, `C1_case` | `input` | `source` value of cases read from `load_cases` |
| `gt_generation.replacement_seed` | integer | none | Seed of replacement draws for cases that fail certification |
| `gt_generation.tendon_tension` | `{min, max}` (N) | 0 to 20 | Uniform range per tendon [Ticozzi2026, Sec. IV-A] |
| `gt_generation.tip_force` | `{min, max}` (N) | -1.5 to 1.5 | Uniform range per component, base frame [Ticozzi2026, Sec. IV-A] |
| `gt_generation.tip_moment` | `{min, max}` (N m) | 0 to 0 | Not drawn when min equals max |
| `gt_generation.certification.prefer` | `direct`, `continuation` | `direct` | Returned equilibrium when both converge |
| `visual.disk_outer_radius`, `visual.disk_thickness`, `visual.tendon_radius` | float (m) or null | null (renderer defaults) | Drawing sizes for renders only ([Blender renders](rendering.md)) |

## Measurement sets, estimation and synthesis requests

The measurement set (`crest/measurements/v1`) is described in [Data formats](data_formats.md#measurement-sets-crestmeasurementsv1-json); the requests that `crest` writes for `crest_synthesize` (`crest/synthesis/v1`) and `crest_estimate` (`crest/estimate/v1`) are described in [Measurements](measurements.md) and [C++ applications](estimation.md).
