# Quickstart: simulated data

This example estimates the 60 simulated configurations of a tendon-driven robot (dataset `C1_helical`) from five noisy positions along the backbone, with the proposed method (linear FEM strain bases) and the baseline on the same measurements.
The measurements are those of the position-only scenario of [[Ticozzi2026]](citing.md#ticozzi2026), shipped with `crest`.
Commands run from the repository root, in the `crest` environment ([Installation](installation.md)).

## Run

`configs/runs/S3.yaml`:

<!-- docs-test: file=configs/runs/S3.yaml -->
```yaml
schema: crest/run/v1
name: S3
data:
  mode: simulated              # simulated (perfect GT) | experimental (reconstructed GT)
  dataset: C1_helical          # registered dataset, or a folder such as data/sim/C1_helical
  runs: all                    # all | [ids]
scenario: null                 # a scenario (configs/scenarios/) synthesizes new measurements
measurements: data/paper/measurements/S3.json   # an existing measurement set skips synthesis
methods: [proposed-vs-baseline]   # sets, presets, or files (crest methods list); if absent, crest run asks
output:
  directory: results/S3        # relative to the working directory
  overwrite: false
post:
  plots: default               # default | none
  render: false                # Blender renders
```

<!-- docs-test: run -->
```bash
crest run configs/runs/S3.yaml
```

`crest run` reads the measurement set (positions at $L/5, 2L/5, \dots, L$ with 1 mm noise), estimates it with both methods, recomputes every metric in Python and compares it with the C++ output, and writes tables and figures.
It prints a summary table per method: the position, tip-direction, and orientation errors along the backbone (mean, SD, maximum), the run time, and the LM iterations.

From positions alone, the rotation of the cross sections about the backbone is not observable; the prior of the proposed method penalizes the strain magnitude and recovers the orientations, while the baseline recovers the positions only ([Ticozzi2026, Sec. IV-D]).

## Outputs

`results/S3/` holds the run file, the measurement set shared by both methods, the tables (`summary.md`, `summary.tex`), the figures (`figures/`), and one folder per method with the estimates, the metrics, and the strain coordinates ([Outputs](outputs.md)).

<!-- docs-test: run -->
```bash
ls results/S3 results/S3/M2_fem_linear
crest compare results/S3 --table latex
crest plot results/S3 --figures F3 F6 --out results/S3/figures_selected
```

The figures ([Figures and tables](plotting.md)): F1 the ground truth of the estimated runs; F2 the estimated backbones of each method colored by error; F3 the mean position and orientation error along the backbone, one curve per method; F4 the strain field of one run; F6 the backbones of all runs of both methods side by side, colored by error.

## One method, or every basis

When a run file names no method, `crest run` asks for one (Enter selects the proposed method with linear FEM bases); `--methods` names them on the command line:

<!-- docs-test: run -->
```bash
crest run configs/runs/S3_ask_method.yaml --methods proposed
```

`configs/runs/S1_all_bases.yaml` synthesizes noisy poses at $L/2$ and $L$ (scenario `S1_pose`) and estimates them with the proposed method and each of its six bases:

<!-- docs-test: run -->
```bash
crest run configs/runs/S1_all_bases.yaml
```

Run files, scenarios, and method files are described in the [Configuration reference](configuration.md); `crest wizard` writes a run file interactively.
