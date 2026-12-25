# Outputs

## Run folder

`crest run RUN.yaml` writes into `output.directory`:

| File | Content |
|---|---|
| `run.yaml` | Byte copy of the run file |
| `pipeline.json` | `crest/pipeline/v1`: the resolved references (dataset, scenario, methods with their labels and files) and the outcome of each step |
| `measurements.json` | The measurement set estimated by every method (`crest/measurements/v1`, [Data formats](data_formats.md#measurement-sets-crestmeasurementsv1-json)) |
| `synthesis.request.json` | The synthesis request (`crest/synthesis/v1`), when the run synthesized its measurements |
| `summary.md`, `summary.tex` | The tables of `crest compare`, one row per method, in the layout of Tables II and III of [[Ticozzi2026]](citing.md#ticozzi2026) |
| `figures/` | The figures of `crest plot` (PDF and 300 dpi PNG), unless `post.plots: none` ([Figures and tables](plotting.md)) |
| `renders/` | With `post.render: true`, the Blender render of the first estimated run ([Blender renders](rendering.md)) |
| `<method name>/` | One folder per method (below) |

`crest estimate` with further methods adds their folders to an existing run folder, provided its measurement set is unchanged; tables and figures then cover every method of the folder.

## Method folder

Each method folder holds the outputs of `crest_estimate` and the files that `crest run` adds:

| File | Content |
|---|---|
| `estimates.bin` | Per run, the estimate at every ground-truth arclength (simulated) or on the dense grid (experimental): arclength, position, rotation, strain; binary format (e) of [Data formats](data_formats.md) |
| `metrics.json` | `crest/metrics/v1`: aggregate and per-run errors (m, rad), times (ms), iterations, tip errors; `null` where a tip direction is missing |
| `per_run.csv` | The per-run values of `metrics.json` |
| `states.json` | `crest/states/v1`: per run, the node arclengths and poses (rotation row-major, translation), the iterations and times, and the strain coordinates $q$ with the basis description (proposed; $\xi(s) = \Phi_\xi(s)\,q + \xi^*$) or the node strains (baseline) |
| `performance.bin` | Binary format (f): the aggregate metrics; for experimental data followed by per-run values |
| `measurements.json` | Byte copy of the measurement set |
| `run.resolved.json` | `crest/run-resolved/v1`: the request after defaults, resolved paths, SHA-256 of the dataset and the measurement set, the fixed LM settings, the number of association warnings, and the build and machine description of `crest_info` (setup, GTSAM version and `config.h` options, solvers, compiler and flags, operating system, architecture, CPU model) |
| `log.txt` | Association warnings and the summary |
| `request.json` | The estimation request (`crest/estimate/v1`) |
| `evaluation.json` | `crest/evaluation/v1`: the metrics recomputed in Python from `estimates.bin` and the dataset, and their comparison with `metrics.json` (agreement within $10^{-12}$ m or rad) |

Reading the outputs from Python:

<!-- docs-test: run setup=s3_results -->
```python
import json
from crest.io import binary

metrics = json.load(open("results/S3/M2_fem_linear/metrics.json"))
print(metrics["aggregate"]["avg_pos_err_m"], metrics["aggregate"]["avg_iterations"])

runs = binary.read_estimate("results/S3/M2_fem_linear/estimates.bin")
first = runs[0]
print(first.run_id, first.records.positions.shape)   # (361, 3): the 361 ground-truth samples

states = json.load(open("results/S3/M2_fem_linear/states.json"))
print(len(states["runs"][0]["q"]))               # 36 strain coefficients of M2
```

`crest_dump --format estimate FILE` prints any binary file as JSON ([Data formats](data_formats.md#crest_dump-output)).
