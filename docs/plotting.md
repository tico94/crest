# Figures and tables

This page describes the evaluation figures and the summary tables.
The figures show the quantities of the figures of [[Ticozzi2026]](citing.md#ticozzi2026), in the same style.

## Usage

<!-- docs-test: usage -->
```bash
crest plot RESULTS... [--figures F1 F2 F3 F4 F6 F7] [--run-id ID] [--cmap jet|viridis|cividis|turbo|plasma] [--out DIR] [--formats pdf png]
crest compare RESULTS... [--table markdown|latex]
```

`RESULTS` is a run folder of `crest run` (all its methods) or one or more method folders (outputs of `crest_estimate`).
`crest plot` draws every figure that applies to the given results into `--out` (default `figures/` of the run folder, or of the first method folder), as PDF and 300 dpi PNG.
The results must all be simulated or all experimental and must estimate the same runs; results of one run of `crest run` always do, since all its methods estimate one measurement set ([Command-line interface](cli.md)).
`crest run` draws the figures of its own output into `figures/` unless the run file sets `post.plots: none`.
`crest paper reproduce --plots` draws them per simulated scenario (B, M1, M2, M3) and per experimental scenario and tag, the parallel-routing runs included, into `figures/<group>/` of its output folder ([Reproducing the paper](reproducing.md)).

Rules:

- a figure shows only the runs that were estimated, and only the ground truth of those runs;
- with one method every figure shows that method; with several methods F1, F3, F6, and F7 compare all of them in one figure, and F2 and F4 are drawn once per method (file names end with the method name, or with the folder name when two results share a method);
- the figures that apply depend on the data: F2 and the F6 batch comparison need simulated data (the F6 comparison also needs two or more methods); the F6 per-run plot and F7 need experimental data.

From Python, every figure has a data function that returns the plotted arrays and a drawing function that returns the figure and the data:

<!-- docs-test: run setup=s3_results -->
```python
from crest import plotting
plotting.style("jet")
fig, data = plotting.f3_mean_errors(["results/S3/M2_fem_linear", "results/S3/B_baseline"])
plotting.save(fig, "figures/F3")          # F3.pdf, F3.png
```

## Figures

| ID | Function | Data |
|---|---|---|
| F1 | `f1_gt_overview(results_list)` | GT of the estimated runs. Simulated: the GT backbones and the base plate. Experimental: disk centers and display spline, colored by group (`groups.yaml`), with top (X-Y) and front (X-Z) views |
| F2 | `f2_error_shapes(results, cmap)` | Simulated, one method: estimated backbones colored by position error (0 to 10+ mm) and orientation error (0 to 20+ deg); histograms with 50 bins, values above the limit in the last bin, mean and median of the unclamped errors |
| F3 | `f3_mean_errors(results_list)` | Mean over the estimated runs of the position error (mm) against $s$, one curve per method: simulated at every GT sample, with a second panel for the orientation error (deg); experimental at the disks |
| F4 | `f4_strain_run(results, run_id)` | One run (default: the first estimated run), one method: angular strains (rad/m) and linear strains in two panels. Simulated: estimate against GT. Experimental: estimate only (no strain GT) |
| F6 | `f6_batch_comparison(results_list, mode, cmap)` | Simulated, two or more methods: the estimated backbones of every run, one panel per method (up to three per row), colored by position error (`lin`, 0 to 15+ mm) or orientation error (`ang`, 0 to 70+ deg), with histograms as F2 |
| F6 | `f6_per_run(results_list)` | Experimental: per-run average position error in percent of $L$ against the tendon displacement (`groups.yaml`), one panel per group of estimated runs and one curve per method; a group without recorded displacements is drawn against the run order |
| F7 | `f7_experimental(results_list, run_ids)` | Experimental, one panel per method: all disks, active disks, display spline, estimated backbone, and, for runs with a measured direction, 4 cm stems along the measured direction (at the measured tip) and along $\hat R(L) e_3$ (at the estimated tip) |

The IDs F5 and F8 are not used.

Conventions shared by the figures:

- Orientation errors in the figures are $\arccos((\mathrm{tr}(R^\top \hat R) - 1)/2)$ in degrees with the trace clamped to $[-1, 3]$. `metrics.json` uses the norm of `SO3::Logmap` (`crest.lie`); on the paper sets the two differ by at most $4.1 \cdot 10^{-9}$ rad in per-run means.
- Experimental position errors are read from the dense output samples at the disk arclengths, as in `crest evaluate`; every run of the shipped dataset has the same disk arclengths.
- The display spline of experimental disk centers is the not-a-knot cubic spline parameterized by the disk index and sampled at 100 points (MATLAB `spline(1:n, pm, tt)`); it is for display only and never enters a metric.
- View angles (azimuth, elevation, as MATLAB `view`): F1 simulated, F2, and F6 at (30, 30), F1 experimental and F7 at (45, 25).

Style: serif text with Computer Modern mathtext (no LaTeX installation needed; `style(usetex=True)` uses LaTeX), IEEE widths of 3.5 in (single column) and 7.16 in (double column), and the colors of the paper: proposed (0.8, 0.3, 0.3), given to M2 when it is among the results and otherwise to the first proposed method; baseline (0.2, 0.4, 0.7); further methods take MATLAB's `lines` colors in order; GT line (0.35, 0.35, 0.35), GT markers (0.5, 0.5, 0.5), active measurements (0.1, 0.1, 0.1); strain components (0.85, 0.33, 0.10), (0.47, 0.67, 0.19), (0.00, 0.45, 0.74).
Baseline curves are dashed.
The error colormap is `jet` by default, as in the paper; `--cmap` selects a perceptually uniform alternative.

## Tables (T1)

`crest compare` prints the layout of Tables II and III of [[Ticozzi2026]](citing.md#ticozzi2026) from `metrics.json`, one row per method ([Command-line interface](cli.md#tables-crest-compare)); `crest run` writes the same tables to `summary.md` and `summary.tex`.
`crest paper reproduce` compares these values with the paper per entry: with the published-setup build all 24 rows with a table entry equal the paper, with the default build 9 of the 12 simulation rows differ in at least one accuracy or iteration cell ([Reproducing the paper](reproducing.md)).
