# C++ applications

The Python package drives five C++ applications, built into `build/conda/bin/`; they can also be used directly.

| Application | Function |
|---|---|
| `crest_estimate` | Estimation of a measurement set with one method; writes the method folder of [Outputs](outputs.md#method-folder) |
| `crest_synthesize` | Measurement synthesis from a dataset and a scenario ([Measurements](measurements.md)) |
| `crest_validate` | Association check of a measurement set against a method's node grid ([Measurements](measurements.md#node-association-and-the-validator)) |
| `crest_info` | Version, build, and machine description (JSON) |
| `crest_dump` | Any binary file of [Data formats](data_formats.md) as JSON |

## `crest_estimate`

<!-- docs-test: usage -->
```bash
crest_estimate REQUEST.json [--overwrite]
crest_estimate --version
```

The applications are in `build/conda/bin/` after the installation; the Python package finds them there (or in `--bin-dir`, `$CREST_BIN_DIR`).

From Python, `crest.estimate.build_request` writes a request from a dataset, a measurement set, and a method file, and `crest.estimate.run_estimate` calls `crest_estimate`; `crest.estimate.paper_request(ENTRY, OUT)` builds the request of an entry of the paper (for example `sim-S3-M2`, `sens-S1-M3-c4`, `exp-E2-567-B`) from the shipped measurement sets.

### Estimation request (`crest/estimate/v1`)

| Key | Content |
|---|---|
| `name` | Name written to the outputs |
| `data` | `mode` (`simulated`, binary format (a); `experimental`, format (d)), `name`, `path`, `sha256` (optional; checked against the file) |
| `measurements` | Path of the measurement set (`crest/measurements/v1`) |
| `method` | `name`, `method` (`proposed` or `baseline`), `estimation_nodes`; `proposed`: `basis`, `basis_parameters` (6 integers), `divisions`, `strain_prior_sigma` (6), `magnus_sigma` (scalar or 6); `baseline`: `Qc_diag` (6, angular first), `relative_error_tol` |
| `query` | `dense_points_between_nodes` (experimental dense output, default 5) |
| `output` | `directory`, `overwrite` (default false) |

Relative paths are taken relative to the folder of the request file; unknown keys are rejected.
The LM settings are fixed and recorded in `run.resolved.json` ([Methods](methods.md#solver)).

Checks before estimating: the dataset SHA-256 against the request and against the measurement set's `dataset.sha256`; the data mode against the set (experimental sets have no injected noise); for every run, the set's $L$ equals the arclength of the run's last sample bit for bit.
An existing output folder is replaced only with `overwrite`, and only if it is a previous `crest_estimate` output (it contains `run.resolved.json`); other folders are never removed.

### Pipeline

`crest_estimate` runs the per-run pipeline that produced the published results:

1. Runs are processed in the order of the measurement set; the ground-truth or experimental run is looked up by its run id.
2. Measurements are passed to the estimators in set order within each type. Poses are attached to node $\lfloor s/\Delta s + 0.5 \rfloor$ with $\Delta s = L/(n-1)$ (S1 gives nodes 5 and 10); strains and positions keep their arclength and are associated by the estimators ([Concepts and conventions](concepts.md#how-measurements-are-attached-to-nodes)). Every noise model is `gtsam::noiseModel::Diagonal::Sigmas(sigma)`.
3. Proposed method: the `SoftRobotModel` is built per run with `divisions` equal divisions of length $L/\text{divisions}$ and $(n-1)/\text{divisions} + 1$ nodes each, inside the solve timer; the solve time is the model construction plus `runMagnusEstimator`. Baseline: the solve time is `runLilgeEstimator`.
4. Simulated data: the query time covers the sampler construction and the queries at every ground-truth arclength; errors are evaluated at every ground-truth sample, the tip position error at the last sample.
5. Experimental data: the dense output has `dense_points_between_nodes` interior points per node interval plus the last node ($(n-1) \cdot 6 + 1 = 61$ samples per run for the defaults); errors are evaluated at every disk with a fresh sampler (timed); the tip-direction error for runs with a measured direction.
6. Aggregates are means and population standard deviations of the per-run values and maxima of the per-run maxima.

The association check runs before the estimation; its warnings are printed and written to `log.txt`.
For S2 with the baseline it reports, for every run, the strain readings at $s = 0.10$ m and $0.30$ m applied at nodes 3 and 8 ($s = 0.12$ m and $0.32$ m); for the proposed method it reports none.
The summary on standard output has the labels and number formats of the published results.

## `crest_info`

JSON with the version, the git commit at configure time, the setup (`default` or `published`), the linear solver of each estimator, `GTSAM_VERSION_STRING`, the GTSAM `config.h` options `GTSAM_USE_TBB`, `GTSAM_USE_SYSTEM_EIGEN`, `GTSAM_SLOW_BUT_CORRECT_BETWEENFACTOR`, `GTSAM_SLOW_BUT_CORRECT_EXPMAP`, `GTSAM_POSE3_EXPMAP`, `GTSAM_ROT3_EXPMAP`, `GTSAM_USE_QUATERNIONS`, the Eigen and TBB versions, compiler, build type, compiler flags, C++ standard library, and the machine (operating system, architecture, CPU model, `GLIBC_TUNABLES`).

<!-- docs-test: run -->
```bash
build/conda/bin/crest_info --compact
```

## Reference results

Reference results of every paper entry, all computed from the shipped measurement sets ([Reproducing the paper](reproducing.md)), are in `references/`:

| File | Setup |
|---|---|
| `published-macos-arm64.json` | Published: GTSAM 4.3a0 and Cholesky, Apple M4 Pro |
| `default-macos-arm64.json` | Default: conda-forge GTSAM 4.3.0, QR in the proposed estimator, Apple M4 Pro |
| `default-linux-x86_64.json` | Default, Linux x86_64 |
| `*-extra-*.json` | The parallel-routing entries beyond the publication, in both setups |

Each entry holds the printed metrics and the SHA-256 of the estimate file.
The published experimental results numbered the runs of each group from 1; `crest_estimate` writes the run ids of the dataset, and `crest paper reproduce` accepts this renumbering (`references/run_ids.json`).
