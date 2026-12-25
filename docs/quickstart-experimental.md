# Quickstart: experimental data

The experimental dataset `uiuc_tdcr` holds 20 runs of a reconfigurable tendon-driven robot (length 0.27 m, 11 disks) [[Dash2026]](citing.md#dash2026): the triangulated centers of the 11 disks and, for 12 runs, the measured direction of the tip axis.
Runs 1 to 15 are the 15 configurations of [[Ticozzi2026]](citing.md#ticozzi2026), Sec. V-A, in three groups of five with different rotated disks and tendon displacements of 10 to 30 mm; runs 16 to 20 use parallel tendon routing and are not part of the paper.
The two scenarios of the paper measure disks 2, 4, 6, 8, 10 (`configs/runs/E1.yaml`) or only disks 6, 8, 10 (`configs/runs/E2.yaml`); errors are evaluated at all 11 disks.
No noise is added: the measurements are the triangulated positions.

## Run

<!-- docs-test: run -->
```bash
crest run configs/runs/E1.yaml
crest run configs/runs/E2.yaml
```

Each command estimates every run of the dataset with the proposed method (linear FEM bases) and the baseline and prints a summary table per method: the position errors at all 11 disks and the tip-direction error (mean, SD, maximum).
The summary covers all 20 runs; the tables of the paper report each group of five separately, which `crest paper reproduce --subset exp` reproduces ([Reproducing the paper](reproducing.md)).
With positions measured only on the distal half of the backbone, the baseline fits the measurements with a nearly uniform shear, which its prior does not penalize, and its errors grow several-fold, while those of the proposed method grow less [Ticozzi2026, Sec. V-C].

A subset of the runs is selected in the run file, as in `configs/runs/E1_parallel.yaml` (runs 16 to 20):

<!-- docs-test: run -->
```bash
crest run configs/runs/E1_parallel.yaml
```

## Tip-direction error

The tip direction was measured as the axis of the distal segment, from two annotated points in each camera view; the rotation about that axis was not measured [Ticozzi2026, Sec. V-A].
The tip-direction error is the angle between the measured axis $d$ and the estimated tip axis $\hat t = \hat R(L)\,e_3$,

$$
\mathrm{atan2}\big(\lVert \hat t \times d \rVert,\; \hat t \cdot d\big),
$$

that is, the error in the tilt of the tip frame; it is insensitive to the estimated rotation about the tip axis.
It is evaluated only for the runs with a measured direction: not for runs 2, 7, and 12 (the 15 mm cases, whose two back-projection planes were nearly parallel) nor for runs 16 to 20.
Each measured direction is the average of six annotations, all within 8 degrees of each other [Ticozzi2026, Sec. V-A], so differences of a few degrees between methods lie within the measurement spread.
The orientation of the other disks is not measured, so experimental runs have no orientation error along the backbone and no strain ground truth.

## Outputs and figures

The outputs have the layout of the simulated quickstart ([Outputs](outputs.md)).
The figures ([Figures and tables](plotting.md)): F1 the disk centers of the estimated runs with a display spline, colored by group; F3 the mean position error at the disks, one curve per method; F4 the estimated strain field of one run; F6 the per-run average position error against the tendon displacement, one panel per group; F7 the disks, the estimated backbones, and the measured and estimated tip directions of one run per panel.

<!-- docs-test: run -->
```bash
crest plot results/E2 --figures F7 --run-id 3 --out results/E2/figures_run3
```

The display spline is a cubic spline through the disk centers, for display only; it never enters a metric.
