# Command-line interface

The command `crest` is the entry point of the Python package.
The package resolves configuration files ([Configuration reference](configuration.md)), calls the C++ applications ([C++ applications](estimation.md), [Measurements](measurements.md)), recomputes the metrics, draws figures and renders, and drives MATLAB for simulated ground truth ([Robot configurations](robots.md)); it never re-implements estimation.
Installation: [Installation](installation.md).

## Commands

| Command | Function |
|---|---|
| `crest doctor [--no-data] [--matlab PATH] [--blender PATH] [--versions]` | Python and packages; C++ applications and `crest_info` (setup, GTSAM version, solvers); every dataset against its manifest; MATLAB and Blender (optional). Prints a hint for every problem; exit 1 if a required check fails |
| `crest wizard [-o RUN.yaml] [--run]` | Interactive creation of a run file (below) |
| `crest methods list`, `crest methods info NAME` | Method presets (label, description, parameters) and method sets |
| `crest run RUN.yaml [--methods M ...] [--non-interactive] [--snap-to-disks]` | Synthesis (unless the run names a measurement set), estimation with every method on that set, Python evaluation, tables (`summary.md`, `summary.tex`), figures (`figures/`); with `post.render: true`, a render of the first estimated run with every method (`renders/`) |
| `crest synthesize RUN.yaml [-o SET.json] [--snap-to-disks]` | Synthesis stage; default output `measurements.json` in the run folder |
| `crest estimate RUN.yaml [--measurements SET.json] [--methods M ...] [--non-interactive]` | Estimation stage on `--measurements`, else the run file's `measurements`, else the run folder's `measurements.json` (from `crest synthesize`); then evaluation, tables, and figures |
| `crest evaluate RESULTS` | Recomputes the metrics in Python and compares them with `metrics.json`, for every method of a run folder or for one method folder; writes `evaluation.json` |
| `crest compare RESULTS... [--table markdown\|latex]` | Summary tables in the layout of Tables II and III of [[Ticozzi2026]](citing.md#ticozzi2026), one row per method |
| `crest plot RESULTS... [--figures F2 ...] [--run-id ID] [--cmap NAME] [--out DIR]` | Figures F1 to F4, F6, F7 ([Figures and tables](plotting.md)) |
| `crest render RESULTS... [--run-id ID ...] [--mode single\|batch] [--preset ...] [--preview]` | Blender renders of run folders or method folders ([Blender renders](rendering.md)) |
| `crest gt generate ROBOT.yaml [--loads CSV] [--matlab PATH] [--out DIR] [--dataset DIR] [--serial] [--n-runs N]` | Simulated ground truth with MATLAB; `--dataset` packages the output ([Robot configurations](robots.md)) |
| `crest datasets list`, `crest datasets info NAME [--verify]` | Dataset registry |
| `crest paper reproduce [--subset sim\|exp\|sensitivity] [--entries PATTERN ...] [--out DIR] [--plots] [--discard-outputs]` | The entries of the paper and the entries beyond the publication, from the shipped measurement sets ([Reproducing the paper](reproducing.md)) |

Exit status: 0 success, 1 failure (a failed step or check), 2 usage or configuration error.
`RESULTS` is a run folder of `crest run` (all its methods) or a method folder inside it.
`--methods` replaces the run file's `methods` ([Methods](methods.md#method-presets): presets and sets).
When neither the run file nor `--methods` names a method, `crest run` and `crest estimate` ask for them: a number from the list of method sets, a set name, or preset names; Enter selects the proposed method with linear FEM bases (M2). With `--non-interactive`, or when standard input ends, they stop with an error that names `--methods`.
The C++ applications are taken from `--bin-dir`, else `$CREST_BIN_DIR`, else `build/conda/bin`.

<!-- docs-test: run -->
```bash
crest --help
crest datasets list
crest datasets info C1_helical --verify
crest methods info B_baseline
```

## Wizard

`crest wizard` asks, in order: data mode; dataset; scenario (a preset, or custom sensors with types and arclengths, or active disks for experimental data); methods (a method set, or a single method, the proposed method with linear FEM bases being the default); for a single method, the number of estimation nodes and, for the proposed method, the basis (with a one-line description of each) and the DOFs per strain component (default M2); run name; runs; output folder.
A custom scenario is written next to the run file as `<name>.scenario.yaml`, with portable random number generation; a single method that differs from its preset is written as `<name>.<method>.method.yaml`.
Invalid answers are explained and asked again.
With `--run` it runs the file at the end.

## Run files

Run files (`crest/run/v1`) are described in the [Configuration reference](configuration.md#run-files); examples are in `configs/runs/`: `S3.yaml` (simulated, M2 and B), `S1_all_bases.yaml` (simulated, the six proposed bases), `E1.yaml` and `E2.yaml` (experimental, M2 and B, all 20 runs), `E1_parallel.yaml` (experimental, M2 and B on the parallel-routing runs), and `S3_ask_method.yaml` (no method, so `crest run` asks).

All methods of a run estimate one measurement set, synthesized once (or read from `measurements`), so the differences between their results come from the methods alone.
The synthesis uses the first method's node count for the association check ([Measurements](measurements.md#node-association-and-the-validator)) and for the node indices recorded in the estimate-file headers; `crest_estimate` checks the association for every method against its own nodes.
A subset of the runs of a paper-mode scenario draws noise for these runs only, so its measurements differ from those of a run over all runs.

### Scenario and dataset

Before synthesis, `crest run` and `crest synthesize` check the scenario against the dataset:

- error: a simulated measurement whose arclength is farther than 0.1 mm from every ground-truth sample (the synthesis takes the nearest sample within this distance), an arclength outside $[0, L]$, or an active disk that the experimental dataset does not have;
- note: a position or pose that is not on an estimation node, and an active disk that is not on a node; the estimators use the nearest node, and `crest_estimate` reports the association per measurement.

S1 to S3 place their sensors at fractions of $L$; these are ground-truth samples of the 15-disk presets C1 to C3 but not, for example, of a robot with 12 disks.
`--snap-to-disks` moves every sensor to the nearest disk $k/n$, $k \ge 1$, which is a ground-truth sample of every dataset produced by `crest gt generate` (24 samples per subsegment), and appends `_disks` to the scenario name.
With $n + 1$ estimation nodes every disk is a node.

## Outputs

`crest run` writes the run folder described in [Outputs](outputs.md).
`crest estimate` with further methods adds their folders to an existing run folder; the tables and figures then cover every method of the folder, provided the measurement set is unchanged (otherwise it stops, or with `output.overwrite` replaces the earlier method folders).

## Python evaluation (`crest evaluate`)

`crest.metrics` recomputes the metrics of [Concepts and conventions](concepts.md#error-metrics) from `estimates.bin` and the dataset named in `run.resolved.json`:

- simulated data: position and rotation errors at every ground-truth sample, per-run averages and maxima, the tip position error at the last sample, absolute and relative to $L$ (the arclength of the run's last ground-truth sample);
- experimental data: position errors at the disks, read from the dense output samples at the disk arclengths (within $10^{-9}$ m; if a disk is not a dense sample, the experimental errors are not recomputed and `evaluation.json` says so), the average relative to $L$ in percent, and the tip-direction error;
- aggregates: means and population standard deviations of the per-run averages, maxima of the per-run maxima.

The rotation error is $\lVert\mathrm{Log}(\hat R^\top R)\rVert$ with the `SO3::Logmap` of the GTSAM build that produced the output (`crest.lie`): the quaternion and atan form of GTSAM 4.3.0 (default setup) or the acos form of commit `d48b1fc` (published setup).
The ground-truth rotations are orthonormal only to the accuracy of the ODE integration, so other angle formulas differ from the C++ metric at the $10^{-12}$ rad level.
Every per-run and aggregate accuracy field must equal `metrics.json` within $10^{-12}$ m or rad (relative fields scaled by $1/L$), run ids and counts exactly; the iteration counts of `metrics.json` and `states.json` must agree.
Timings are not recomputed.

<!-- docs-test: run setup=s3_results -->
```bash
crest evaluate results/S3
```

## Tables (`crest compare`)

`crest compare` prints one table for simulated and one for experimental results, in the layout of Tables II and III of [Ticozzi2026]: positions in mm, tip position in percent of $L$, rotations in degrees, times in ms (mean and population standard deviation of the total time per run), and iterations.
Every value is `metrics.json` printed as `crest_estimate` prints its summary and then rounded to two decimals, so the tables of a paper reproduction equal the printed metrics of the reference results.
`--table latex` writes a `booktabs` table.

## Python API

`crest.api` has one function per command (`run`, `synthesize`, `estimate`, `methods`, `evaluate`, `compare`, `plot`, `doctor`, `datasets_list`, `paper_reproduce`, `gt_generate`); `crest.run(run_file, methods=None)` is re-exported at package level.
The API never prompts: a run without methods needs `methods=["proposed"]` (or any set, preset, or file).

<!-- docs-test: run -->
```python
import crest
from crest import api
crest.run("configs/runs/E2.yaml")                         # M2 and B on one measurement set
crest.run("configs/runs/S3_ask_method.yaml", methods=["all-bases"])
print(api.compare(["results/E2"], "latex"))
api.plot(["results/S3_ask_method"], figures=["F3"])
```

Modules: `config` (run files, resolution, scenario check), `io`, `datasets`, `synthesis`, `estimate`, `runner` (C++ applications and the run pipeline), `metrics`, `lie`, `paper`, `compare`, `plotting`, `robot` and `gt` (ground truth with MATLAB), `doctor`, `wizard`, `cli`, `api`, `blender` (scene description, Blender script, driver); reference: [Python API](api/python.md).
