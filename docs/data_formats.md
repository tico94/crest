# Data formats

This page defines every file format read or written by `crest`: the binary formats (a) to (f), in which the published results were stored, the CSV tables of the simulated datasets, the measurement-set files, and the dataset manifests.
The readers and writers are `crest/io/FileFormats.h` and `crest/io/MeasurementSetIO.h` in C++ and `crest.io.binary`, `crest.io.tables`, `crest.io.measurements`, and `crest.datasets` in Python.
`crest_dump` prints any binary file and any measurement set as JSON.

## Conventions

- All binary files are little-endian, with `int32` fields of 4 bytes and IEEE 754 `double` fields of 8 bytes, without padding or alignment.
- Readers accept a file only if the declared counts consume every byte; truncated files and trailing bytes are errors.
  Writing a file that was read reproduces it byte for byte.
- Units are SI: m, rad, N, Pa; angular strain in 1/m, linear strain dimensionless.
- Strains are ordered $[k; p] = [k_x, k_y, k_z, p_x, p_y, p_z]$: bending about $x$ and $y$, torsion, shear in $x$ and $y$, extension.
  The reference strain is $\xi^* = [0, 0, 0, 0, 0, 1]$ (straight, unstretched rod with tangent $+z$).
- Rotation matrices are stored as 9 doubles in column-major order ($R_{00}, R_{10}, R_{20}, R_{01}, \dots$), as written by MATLAB `reshape` and read by `Eigen::Map<const Eigen::Matrix3d>`.
- The base frame is the world frame, $g(0) = I_4$.

## The 152-byte record

Formats (a) to (e) store backbone samples as records of 19 doubles:

| Offset | Field | Doubles | Content |
|---|---|---|---|
| 0 | `s` | 1 | Arclength (m) |
| 8 | `p` | 3 | Position in the base frame (m) |
| 32 | `R` | 9 | Rotation matrix, column-major |
| 104 | `strain` | 6 | Strain $[k; p]$; in GT files written as $[u; v]$ (angular, then linear), which is the same ordering |

## (a) Simulated GT batch (`data/sim/*/gt.bin`)

| Field | Type | Content |
|---|---|---|
| `n_runs` | int32 | Number of runs |
| per run: `run_id` | int32 | Run id (matches `loads.csv` and `certificate.csv`) |
| per run: `n_nodes` | int32 | Number of samples |
| per run: records | 152 bytes each | `n_nodes` records |

Writers: `crest_generate_gt.m` (through `crest gt generate`), `crest::io::serializeGtBatch`, `crest.io.binary.write_gt_batch`.
The run length is the arclength of the last sample.

## (b) Single-run GT

`int32 n_nodes` followed by `n_nodes` records.
A single-run variant of (a), read and written by `crest.io.binary.read_gt_single` and `write_gt_single`.

## (c) Experimental positions (per-group files of the published results)

Layout (a).
Only `s` (disk arclength) and `p` (triangulated disk center) are data: every rotation is the identity and every strain is $[0, 0, 0, 0, 0, 1]$ (placeholders).
The readers check the placeholders and expose positions only; the writers write the placeholders.

## (d) Experimental positions with tip direction (`data/exp/*/runs.bin`)

| Field | Type | Content |
|---|---|---|
| `n_runs` | int32 | Number of runs |
| per run: block of (a) | | `run_id`, `n_nodes`, records (with the placeholders of (c)) |
| per run: `has_tip_direction` | int32 | 1 if a tip direction was measured, otherwise 0; other values are errors |
| per run: `d` | 3 doubles | Unit tip-axis direction in the base frame, proximal to distal; zeros when the flag is 0 |

`crest::batch::readExperimentalRun`, used by the estimators, normalizes `d`; the readers of `crest::io` and `crest.io.binary` keep the stored values.
The tip direction is evaluation ground truth only.

## (e) Estimate file

| Field | Type | Content |
|---|---|---|
| `n_runs` | int32 | Number of runs |
| per run: `run_id` | int32 | Run id |
| per run: `n_nodes` | int32 | Number of output samples |
| per run: `n_active` | int32 | Number of active indices |
| per run: `active` | `n_active` × int32 | Indices of the nodes at or below each measurement (metadata for plotting: for each measurement the index $\lfloor (n-1)\,s/L + 10^{-9} \rfloor$, sorted, without repetitions) |
| per run: records | 152 bytes each | Estimated samples; `strain` is $[k; p]$ |

Writers: `crest_estimate` (`estimates.bin`, [Outputs](outputs.md)), `crest::io::serializeEstimateBatch`, `crest.io.binary.write_estimate`.
Simulated runs have one sample per GT sample; experimental runs have $(n-1) \cdot 6 + 1 = 61$ samples (5 interior points per node interval).
`crest_estimate` writes the dataset run ids; the per-group experimental files of the published results number their runs from 1 instead ([Estimation](estimation.md#reference-results)).

## (f) Performance file

Entries of 120 bytes:

| Offset | Field | Type |
|---|---|---|
| 0 | `N_nodes` | int32 |
| 4 | `N_measurements` | int32 |
| 8 | `avg_pos_err`, `std_pos_err`, `max_pos_err` | 3 doubles (m) |
| 32 | `avg_rot_err`, `std_rot_err`, `max_rot_err` | 3 doubles (rad) |
| 56 | `avg_est_time`, `std_est_time`, `avg_qry_time`, `std_qry_time`, `avg_total_time`, `std_total_time` | 6 doubles (ms) |
| 104 | `avg_iters`, `std_iters` | 2 doubles |

- An older layout of 116 bytes has no `N_measurements` field.
- Experimental files store the tip-direction error in the three rotation fields and append, after the entries, `int32 n_runs` and per run three doubles: `avg_pos_err_pct` (mean disk position error in percent of the backbone length), `iterations`, `tip_rot_err_deg` (NaN for runs without a measured tip direction).
- Layout selection, identical in C++ and Python: a file size that is a multiple of 120 gives 120-byte entries without a per-run block; otherwise the smallest $k \ge 1$ for which $k$ entries, `n_runs`, and `n_runs` × 24 bytes fill the file exactly gives an experimental file; otherwise a multiple of 116 gives the 116-byte layout; any other size is an error.
  The first two cases cannot be confused, since $120k + 4 + 24n$ is never a multiple of 8.
- `crest_estimate` writes `performance.bin` in this format: one entry (`N_measurements` 0 for simulated data; the number of measurements per run for experimental data), followed by the per-run block for experimental data.

## (g) GT certificate (`data/sim/*/certificate.csv`)

Header `run_id,certified,n_steps,max_abs_res,n_sign_changes,n_sigma_dips,min_dip_ratio,direct_converged,direct_max_dp_m,bistable,returned`; one row per run, written by MATLAB `writetable`.
`certified`, `direct_converged`, and `bistable` are 0 or 1; `returned` is `direct` or `continuation`, the equilibrium returned by `solveHelicalCertified.m`; `direct_max_dp_m` is NaN when the direct solve did not converge.

## (h) Load cases (`data/sim/*/loads.csv`)

Header `run_id,F1_N,...,Fm_N,Ftex_x_N,Ftex_y_N,Ftex_z_N[,Mtex_x_Nm,Mtex_y_Nm,Mtex_z_Nm][,source]`: tendon tensions (N) of the $m$ tendons, the tip force in the base frame (N), and optionally the tip moment in the base frame (Nm; absent means zero).
The generator writes the moment columns only when the robot file gives a tip-moment range with min < max.
The optional column `source` gives the origin of each load case: `input` (copied from a load-case file), `C1_case` (copied from the load cases of robot C1), `sampled` (drawn with the seed of the robot file), or `replacement` (drawn with the replacement seed after the original case failed certification).
Values are parsed with correct rounding; the Python writers print `repr()` values and NaN, `Inf`, `-Inf` as MATLAB does.

## Measurement sets (`crest/measurements/v1`, JSON)

The input of the estimators: the exact measurements of every run, so that noise realizations are reproducible on every platform.

```json
{
  "schema": "crest/measurements/v1",
  "scenario": "S2_strain_pose",
  "rng": {"mode": "paper", "seed": 42},
  "validator_nodes": 11,
  "dataset": {"name": "C1_helical", "sha256": "58ea82da..."},
  "generator": {"program": "crest_synthesize", "setup": "default", "gtsam": "4.3.0", "compiler": "GNU 15.3.0",
                "stdlib": "libstdc++ 20260612", "noise": "paper: std::normal_distribution per perturbation (libstdc++ 20260612)",
                "position_draw_order": "zyx"},
  "runs": [
    {
      "run_id": 1,
      "L": 0.39999999999999997,
      "active_indices": [2, 5, 7, 10],
      "measurements": [
        {"type": "strain", "s": 0.09999999999999999, "value": [0.1, 0.2, 0.3, 0.0, 0.0, 1.0], "sigma": [0.158, 0.158, 0.158, 0.158, 0.158, 0.158]},
        {"type": "pose", "s": 0.39999999999999997, "value": {"R": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "t": [0, 0, 0.4]}, "sigma": [0.0316, 0.0316, 0.0316, 0.00316, 0.00316, 0.00316]},
        {"type": "position", "s": 0.08, "value": [0.0, 0.01, 0.08], "sigma": [0.00316, 0.00316, 0.00316]}
      ]
    }
  ]
}
```

| Key | Content |
|---|---|
| `schema` | Always `crest/measurements/v1` |
| `scenario` | Scenario name |
| `rng` | `mode`: `paper`, `portable` ([Measurements](measurements.md)), or `none` (no injected noise, experimental data); `seed`: the `std::mt19937` seed, 0 to $2^{32} - 1$, `null` exactly when `mode` is `none` |
| `validator_nodes` | Node count the set was checked against ([Measurements](measurements.md#node-association-and-the-validator)), or `null` |
| `dataset` | `name` and `sha256` (or `null`) of the source dataset file, or `null` |
| `generator` | Provenance of the values as string pairs (program, build setup, GTSAM version, compiler, C++ standard library, noise algorithm, position draw order of paper mode), or `null`; paper-mode values depend on all of them ([Measurements](measurements.md)) |
| `runs[].run_id` | Run id, unique within the set |
| `runs[].L` | Backbone length of the run (m), the arclength of the last GT sample |
| `runs[].active_indices` | Header metadata of the estimate file (format e) |
| `runs[].measurements[]` | In synthesis order; `type`, `s` (requested arclength, m, in $[0, L]$), `value`, `sigma` |

| Type | `value` | `sigma` (noise-model standard deviations after inflation) |
|---|---|---|
| `position` | `[x, y, z]` (m) | 3 values (m) |
| `pose` | `{"R": 3 rows of 3, row-major, "t": [x, y, z]}` | 6 values in the `gtsam::Pose3` tangent order: rotation (rad), then translation (m) |
| `strain` | `[kx, ky, kz, px, py, pz]` | 6 values |

Doubles are JSON numbers with round-trip precision (C++: nlohmann_json, Grisu2; Python: `repr`) and are read with correct rounding, so a write-read cycle in either language, or across the two, is bit-identical (tests `io.test_io` and `python/tests/test_crest_dump.py`).
NaN and infinities are rejected, as are unknown keys, sizes other than those above, non-positive sigmas, and arclengths outside $[0, L]$.

## Dataset folders and manifests (`crest/dataset/v1`)

A dataset is a folder `data/sim/<name>/` or `data/exp/<name>/` with a `manifest.yaml`, a `README.md`, and its files.

| Key | Content |
|---|---|
| `schema`, `name`, `kind`, `description` | `crest/dataset/v1`; the folder name; `simulated` or `experimental` |
| `files.<role>` | `path`, `format`, `bytes`, `sha256`; roles `gt`, `loads`, `certificate`, `robot` (simulated, required), `generation`, `routing_plot` (simulated, optional), `runs`, `groups` (experimental, required), `hardware` (experimental, optional: the robot dimensions used by renders, `crest/exp-hardware/v1`) |
| `content` | Simulated: `n_runs`, `run_ids`, `samples_per_run`, `length_m` (nominal $L$), `grid: uniform`, `grid_tolerance_m`. Experimental: `n_runs`, `run_ids`, `disks_per_run`, `disk_arclengths_m` (stored values), `runs_with_tip_direction` |
| `provenance` | `created`, `generator`, `sources` (original paths with SHA-256), `notes` |
| `citations` | Citation keys of [Citing and references](citing.md), for example `Ticozzi2026`, `Dash2026` |
| `local_only`, `notice` | `true` with a notice for data that may not be published yet |

`crest.datasets.verify` checks sizes and hashes, then the content against the parsed files: run ids, sample counts, the arclength grid, the robot file, the load cases and certificate (simulated), the disk arclengths, tip-direction flags, and groups (experimental).
`python3 tools/dataset_manifest.py check` runs it on every dataset; `update DIR` refreshes the sizes and hashes after an intended change.

Experimental datasets carry a `groups.yaml` (`crest/exp-groups/v1`): groups of runs with their tags, the corresponding group of [Ticozzi2026] and the tendon displacements, each with its status (`confirmed`, `unconfirmed`, `inferred`), and one entry per run.

Simulated datasets generated by `crest gt generate` also hold `generation.json` (role `generation`, format `generation_json`) and `routing.png` (role `routing_plot`, format `png`); `C1_helical` holds `routing.png` only.

Robot files (`robot.yaml`, `crest/robot/v1`) are defined in [Configuration reference](configuration.md#robot-files) and [Robot configurations](robots.md); `crest.robot.load_robot` validates them.
YAML is read by PyYAML (YAML 1.1): exponents need a sign (`54.0e+9`), since `54.0e9` is read as a string.

## Generator files (MATLAB)

`robot.json` (`crest/robot-matlab/v1`) is the robot file as passed to MATLAB, written by `crest.robot.write_matlab_json` into the work folder of a generation (not part of a dataset, which holds `robot.yaml`): name, length, disk count, cross section, material, disk mass, tendons, and the `gt_generation` options. Angle expressions stay strings; every float is a string holding its Python `repr`, which MATLAB parses with `str2double` (correctly rounded), so that both languages hold the same doubles. `loads_file` is the absolute path of the load cases; `loads_label` is the same path relative to the repository root (or the file name), the value recorded in `generation.json`.

`generation.json` (`crest/gt-generation/v1`, `jsonencode`) records a generation: robot name, MATLAB version and platform (`computer`), finish time and elapsed time (s), run, tendon, and disk counts, $L$, the options (`loads_file` as `loads_label`, `case_label`, `seed`, `replacement_seed`, `max_attempts`, the load ranges, `prefer`), the replacements (per replacement the run id, the original loads, the number of attempts, and the reasons for each failed certification), the number of runs returned by the direct solve and by continuation, the bistable runs, and the largest final residual.

## `crest_dump` output

`crest_dump --format FORMAT [--pretty] FILE` prints one JSON object with key `format` and:

| Format | Keys |
|---|---|
| `gt_batch` | `runs`: per run `run_id`, `n_samples`, `s`, `p`, `R`, `strain` (arrays of the stored values; `R` column-major) |
| `gt_single` | `n_samples`, `s`, `p`, `R`, `strain` |
| `exp_positions` | `runs`: per run `run_id`, `n_samples`, `s`, `p` |
| `exp_posdir` | as `exp_positions`, plus `has_tip_direction` (boolean) and `tip_direction` (stored values) |
| `estimate` | `runs`: per run `run_id`, `active_indices`, `n_samples`, `s`, `p`, `R`, `strain` |
| `performance` | `entry_bytes` (120 or 116), `entries` (`N_nodes`, `N_measurements` or `null`, and the 14 named values), `per_run` (`null`, or per run `avg_pos_err_pct`, `iterations`, `tip_rot_err_deg`) |
| `measurements` | `content`: the set as re-serialized by the C++ writer |

Doubles have round-trip precision; NaN, `Infinity`, and `-Infinity` are printed as strings.
`crest.io.binary.dump_dict` builds the same object in Python, and `crest.io.binary.canonical` compares two such objects by the bit patterns of their doubles.
Exit status: 0 on success, 1 for a malformed file, 2 for a usage error.
